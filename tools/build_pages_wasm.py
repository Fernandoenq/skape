"""
Empacotador oficial do Skape Completo (Frontend Real + Backend FastAPI Python 3.12
via Pyodide WebAssembly em Web Worker) para publicação estática no GitHub Pages.

Uso:
    python tools/build_pages_wasm.py

Gera `dist-pages/` contendo:
- Todo o `frontend/` autêntico (index.html + 11 módulos ES em `src/*.js`);
- `skape-backend.zip` com `app/` + `core/` (145+ motores CAD/BIM, topologia B-Rep,
  leitor/gravador binário .SKP e motor virtual Zero-DLL);
- `pyodide-bridge.js` (interceptador `window.fetch` -> ASGI Web Worker + download de
  arquivos salvos/exportados + indicador não-bloqueante de boot WebAssembly);
- `pyodide-worker.js` (runtime Python 3.12 WebAssembly + FastAPI ASGI + seed de 3
  projetos `.skp` multi-componentes para a Página Inicial).
"""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT_DIR = Path(__file__).resolve().parent.parent
FRONTEND_DIR = ROOT_DIR / "frontend"
DIST_DIR = ROOT_DIR / "dist-pages"
BUILD_TAG = "20261210_wasm8"

PINNED_PURE_WHEELS = [
    "sniffio==1.3.1",
    "anyio==4.6.2.post1",
    "starlette==0.41.3",
    "fastapi==0.115.6",
    "python-multipart==0.0.20",
]

EXCLUDED_DIRS = {"__pycache__", ".pytest_cache", "data", ".git"}
EXCLUDED_SUFFIXES = {".pyc", ".pyo", ".pyd", ".dll", ".so"}


PYODIDE_BRIDGE_JS = r"""/* Skape Pyodide WebAssembly ASGI Bridge (Zero-DLL Browser Runtime) */
(function () {
  "use strict";

  const origFetch = window.fetch.bind(window);
  const worker = new Worker("./pyodide-worker.js?v=__BUILD_TAG__");

  let resolveReady;
  let rejectReady;
  let isReady = false;
  const readyPromise = new Promise((res, rej) => {
    resolveReady = res;
    rejectReady = rej;
  });

  let nextReqId = 1;
  const pending = new Map();

  // Indicador discreto de inicialização do motor Python 3.12 WebAssembly
  let pillEl = null;
  function ensureBootPill() {
    if (pillEl || !document.body) return pillEl;
    pillEl = document.createElement("div");
    pillEl.id = "skape-wasm-boot-pill";
    pillEl.style.cssText = [
      "position:fixed",
      "right:16px",
      "bottom:34px",
      "z-index:99999",
      "display:flex",
      "align-items:center",
      "gap:10px",
      "padding:8px 14px",
      "border-radius:8px",
      "background:rgba(15,23,42,0.94)",
      "color:#f8fafc",
      "font:500 12px/1.35 system-ui,-apple-system,Segoe UI,Roboto,sans-serif",
      "box-shadow:0 10px 25px rgba(0,0,0,0.28)",
      "border:1px solid rgba(56,189,248,0.35)",
      "transition:opacity 0.35s ease,transform 0.35s ease",
      "pointer-events:none",
    ].join(";");
    pillEl.innerHTML =
      '<span id="skape-wasm-dot" style="width:8px;height:8px;border-radius:50%;background:#38bdf8;box-shadow:0 0 8px #38bdf8;flex-shrink:0"></span>' +
      '<span id="skape-wasm-msg">Inicializando motor Python 3.12 + B-Rep WebAssembly...</span>';
    document.body.appendChild(pillEl);
    return pillEl;
  }

  function updateBootStatus(text, state) {
    const apply = () => {
      const el = ensureBootPill();
      if (!el) return;
      const msg = el.querySelector("#skape-wasm-msg");
      const dot = el.querySelector("#skape-wasm-dot");
      if (msg) msg.textContent = text;
      if (dot) {
        if (state === "ready") {
          dot.style.background = "#22c55e";
          dot.style.boxShadow = "0 0 8px #22c55e";
          el.style.borderColor = "rgba(34,197,94,0.45)";
          setTimeout(() => {
            if (el) {
              el.style.opacity = "0";
              el.style.transform = "translateY(6px)";
              setTimeout(() => el.remove(), 400);
            }
          }, 1800);
        } else if (state === "error") {
          dot.style.background = "#ef4444";
          dot.style.boxShadow = "0 0 8px #ef4444";
          el.style.borderColor = "rgba(239,68,68,0.55)";
        }
      }
    };
    if (document.body) apply();
    else window.addEventListener("DOMContentLoaded", apply, { once: true });
  }

  updateBootStatus("Carregando runtime Python 3.12 WebAssembly...", "boot");

  function triggerBrowserDownload(name, buffer, mime) {
    try {
      const blob = new Blob([buffer], { type: mime || "application/octet-stream" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = name || "modelo_skape.skp";
      a.style.display = "none";
      document.body.appendChild(a);
      a.click();
      setTimeout(() => {
        URL.revokeObjectURL(url);
        a.remove();
      }, 1500);
    } catch (err) {
      console.warn("[Skape WASM] Falha ao iniciar download no navegador:", err);
    }
  }

  worker.addEventListener("message", (ev) => {
    const msg = ev.data || {};
    if (msg.type === "boot-progress") {
      updateBootStatus(msg.text, "boot");
      return;
    }
    if (msg.type === "ready") {
      isReady = true;
      window.__SKAPE_WASM_READY__ = true;
      updateBootStatus("Motor Python 3.12 + 145 Engines CAD/BIM ativos (WebAssembly)", "ready");
      resolveReady();
      return;
    }
    if (msg.type === "boot-error") {
      window.__SKAPE_WASM_ERROR__ = msg.error;
      console.error("[Skape WASM] Erro de inicialização:", msg.error);
      updateBootStatus("Falha ao iniciar motor WebAssembly: " + msg.error, "error");
      rejectReady(new Error(msg.error));
      return;
    }
    if (msg.type === "asgi-response") {
      const entry = pending.get(msg.id);
      if (!entry) return;
      pending.delete(msg.id);
      if (msg.error) {
        entry.reject(new Error(msg.error));
        return;
      }
      if (msg.download && msg.download.buffer && msg.download.name) {
        triggerBrowserDownload(msg.download.name, msg.download.buffer, msg.download.mime);
      }
      const headers = new Headers();
      for (const [k, v] of msg.headers || []) {
        try {
          headers.append(k, v);
        } catch (_) {}
      }
      const status = msg.status || 200;
      const nullBody = status === 101 || status === 204 || status === 205 || status === 304;
      const response = new Response(nullBody ? null : msg.body, {
        status,
        headers,
      });
      entry.resolve(response);
    }
  });

  worker.addEventListener("error", (err) => {
    console.error("[Skape WASM] Worker error:", err);
    updateBootStatus("Erro no Worker WebAssembly", "error");
  });

  function extractAsgiPath(urlObj) {
    const p = urlObj.pathname || "/";
    for (const prefix of ["/api/", "/health", "/thumbnails/"]) {
      const idx = p.indexOf(prefix);
      if (idx !== -1) {
        return p.slice(idx);
      }
    }
    return null;
  }

  window.fetch = async function skapeWasmFetch(input, init) {
    let rawUrl = typeof input === "string" ? input : (input && input.url) || "";
    let urlObj;
    try {
      urlObj = new URL(rawUrl, window.location.href);
    } catch (_) {
      return origFetch(input, init);
    }

    // Apenas interceptar chamadas ao mesmo host que apontam para rotas do backend FastAPI
    if (urlObj.origin !== window.location.origin) {
      return origFetch(input, init);
    }
    const asgiPath = extractAsgiPath(urlObj);
    if (!asgiPath) {
      return origFetch(input, init);
    }

    if (!isReady) {
      await readyPromise;
    }

    // Construir Request padrão do navegador para serializar JSON, texto, Blob e FormData (multipart)
    const rawMethod = ((init && init.method) || (typeof input === "object" && input.method) || "GET").toUpperCase();
    const hasBody = rawMethod !== "GET" && rawMethod !== "HEAD" && init && init.body !== undefined && init.body !== null;
    const req = new Request(urlObj.origin + asgiPath + urlObj.search, {
      method: rawMethod,
      headers: (init && init.headers) || (typeof input === "object" && input.headers) || undefined,
      body: hasBody ? init.body : undefined,
    });

    const method = req.method.toUpperCase();
    const headersList = [];
    req.headers.forEach((value, key) => {
      headersList.push([key.toLowerCase(), value]);
    });

    let bodyBuffer = new ArrayBuffer(0);
    if (hasBody) {
      bodyBuffer = await req.arrayBuffer();
    }

    const id = nextReqId++;
    return new Promise((resolve, reject) => {
      pending.set(id, { resolve, reject });
      worker.postMessage(
        {
          type: "asgi-request",
          id,
          method,
          path: asgiPath,
          query: urlObj.search ? urlObj.search.slice(1) : "",
          headers: headersList,
          body: bodyBuffer,
        },
        bodyBuffer.byteLength > 0 ? [bodyBuffer] : []
      );
    });
  };
})();
"""


PYODIDE_WORKER_JS = r"""/* Skape Python 3.12 FastAPI ASGI Web Worker (Pyodide 0.27.2) */
"use strict";

const PYODIDE_BASE = "https://cdn.jsdelivr.net/pyodide/v0.27.2/full/";
importScripts(PYODIDE_BASE + "pyodide.js");

let pyodide = null;
let asgiDispatcher = null;

function reportProgress(text) {
  self.postMessage({ type: "boot-progress", text });
}

async function bootBackend() {
  try {
    reportProgress("Iniciando Python 3.12 WebAssembly (Pyodide)...");
    pyodide = await loadPyodide({ indexURL: PYODIDE_BASE });

    reportProgress("Carregando NumPy, Pillow & Pydantic em WebAssembly...");
    await pyodide.loadPackage(["numpy", "pillow", "pydantic", "ssl", "hashlib", "pydecimal"]);

    reportProgress("Extraindo FastAPI + 145 motores CAD/BIM & Topologia B-Rep...");
    const zipResp = await fetch("./skape-backend.zip?v=__BUILD_TAG__");
    if (!zipResp.ok) {
      throw new Error("Falha ao baixar skape-backend.zip: HTTP " + zipResp.status);
    }
    const zipBytes = new Uint8Array(await zipResp.arrayBuffer());
    pyodide.FS.writeFile("/skape-backend.zip", zipBytes);

    await pyodide.runPythonAsync(`
import os
import sys
import zipfile

os.environ["SKAPE_VIRTUAL_SDK"] = "1"
os.makedirs("/skape", exist_ok=True)
with zipfile.ZipFile("/skape-backend.zip", "r") as zf:
    zf.extractall("/skape")
os.remove("/skape-backend.zip")

for _p in ("/skape/vendor", "/skape"):
    if _p not in sys.path:
        sys.path.insert(0, _p)

# Emscripten single-thread Worker: executar run_in_threadpool inline no próprio Web Worker
# (sem bloquear a thread principal de UI/Three.js e sem exigir SharedArrayBuffer/COOP-COEP)
import starlette.concurrency
import anyio.to_thread

async def _wasm_inline_threadpool(func, *args, **kwargs):
    return func(*args, **kwargs)

async def _wasm_inline_run_sync(func, *args, abandon_on_cancel=False, cancellable=False, limiter=None):
    return func(*args)

starlette.concurrency.run_in_threadpool = _wasm_inline_threadpool
anyio.to_thread.run_sync = _wasm_inline_run_sync

# Semear 3 modelos .skp multi-componentes com miniaturas isométricas na Página Inicial
from core.su_virtual_api import seed_virtual_sample_models
seed_virtual_sample_models("/skape_samples")

from app.main import app as _fastapi_app
import asyncio
import json

_DOWNLOAD_EXTENSIONS = (".skp", ".obj", ".ifc", ".glb", ".gltf", ".dxf", ".stl", ".xlsx", ".csv", ".pdf", ".svg")

def _detect_saved_file(path_route: str, req_bytes: bytes, resp_bytes: bytes, status_code: int):
    if status_code != 200:
        return None
    if not any(tok in path_route for tok in ("/save", "/export", "/convert-dxf", "/cutlist", "/abnt-drawing-sheet")):
        return None
    candidates = []
    for raw in (resp_bytes, req_bytes):
        if not raw:
            continue
        try:
            obj = json.loads(raw.decode("utf-8"))
            if isinstance(obj, dict):
                for key in ("saved_path", "path", "output_path", "file_path", "dxf_path", "ifc_path", "glb_path", "xlsx_path"):
                    val = obj.get(key)
                    if isinstance(val, str) and val:
                        candidates.append(val)
        except Exception:
            pass
    for cpath in candidates:
        if os.path.isfile(cpath):
            low = cpath.lower()
            if low.endswith(_DOWNLOAD_EXTENSIONS) or "/save" in path_route or "/export" in path_route:
                try:
                    with open(cpath, "rb") as fh:
                        data = fh.read()
                    return (os.path.basename(cpath), data)
                except Exception:
                    pass
    return None

async def _skape_dispatch_asgi(method: str, path: str, query_string: str, headers_js, body_js):
    req_bytes = bytes(body_js.to_py()) if body_js is not None else b""
    raw_headers = []
    for pair in headers_js.to_py():
        raw_headers.append((str(pair[0]).lower().encode("latin-1"), str(pair[1]).encode("latin-1")))

    scope = {
        "type": "http",
        "asgi": {"version": "3.0", "spec_version": "2.3"},
        "http_version": "1.1",
        "method": str(method).upper(),
        "scheme": "https",
        "path": str(path),
        "raw_path": str(path).encode("utf-8"),
        "query_string": str(query_string or "").encode("latin-1"),
        "root_path": "",
        "headers": raw_headers,
        "client": ("127.0.0.1", 0),
        "server": ("skape.wasm", 443),
    }

    sent_request = False
    done_event = asyncio.Event()
    status_code = 500
    resp_headers = []
    resp_chunks = []

    async def receive():
        nonlocal sent_request
        if not sent_request:
            sent_request = True
            return {"type": "http.request", "body": req_bytes, "more_body": False}
        await done_event.wait()
        return {"type": "http.disconnect"}

    async def send(message):
        nonlocal status_code, resp_headers
        mtype = message.get("type")
        if mtype == "http.response.start":
            status_code = int(message.get("status", 200))
            resp_headers = [
                [k.decode("latin-1"), v.decode("latin-1")]
                for k, v in message.get("headers", [])
            ]
        elif mtype == "http.response.body":
            chunk = message.get("body", b"")
            if chunk:
                resp_chunks.append(bytes(chunk))
            if not message.get("more_body", False):
                done_event.set()

    try:
        await _fastapi_app(scope, receive, send)
    finally:
        done_event.set()
    resp_bytes = b"".join(resp_chunks)
    dl = _detect_saved_file(str(path), req_bytes, resp_bytes, status_code)
    return {
        "status": status_code,
        "headers": resp_headers,
        "body": resp_bytes,
        "download_name": dl[0] if dl else None,
        "download_bytes": dl[1] if dl else None,
    }
`);

    asgiDispatcher = pyodide.globals.get("_skape_dispatch_asgi");
    self.postMessage({ type: "ready" });
  } catch (err) {
    self.postMessage({
      type: "boot-error",
      error: err && err.message ? err.message : String(err),
    });
  }
}

const bootPromise = bootBackend();
let requestChain = Promise.resolve();

async function processSingleAsgiRequest(msg) {
  await bootPromise;
  if (!asgiDispatcher) {
    self.postMessage({
      type: "asgi-response",
      id: msg.id,
      error: "Backend Python WebAssembly indisponível",
    });
    return;
  }

  try {
    const bodyUint8 = new Uint8Array(msg.body || new ArrayBuffer(0));
    const pyRes = await asgiDispatcher(
      msg.method,
      msg.path,
      msg.query || "",
      msg.headers || [],
      bodyUint8
    );
    const resMap = pyRes.toJs({ dict_converter: Object.fromEntries });
    pyRes.destroy();

    const outBody = resMap.body instanceof Uint8Array
      ? resMap.body.slice().buffer
      : new Uint8Array(resMap.body || []).buffer;

    const transferList = [outBody];
    let downloadObj = null;
    if (resMap.download_name && resMap.download_bytes) {
      const dlBuf = resMap.download_bytes instanceof Uint8Array
        ? resMap.download_bytes.slice().buffer
        : new Uint8Array(resMap.download_bytes).buffer;
      transferList.push(dlBuf);
      downloadObj = {
        name: resMap.download_name,
        buffer: dlBuf,
        mime: "application/octet-stream",
      };
    }

    self.postMessage(
      {
        type: "asgi-response",
        id: msg.id,
        status: resMap.status,
        headers: resMap.headers,
        body: outBody,
        download: downloadObj,
      },
      transferList
    );
  } catch (err) {
    self.postMessage({
      type: "asgi-response",
      id: msg.id,
      error: err && err.message ? err.message : String(err),
    });
  }
}

self.addEventListener("message", (ev) => {
  const msg = ev.data || {};
  if (msg.type !== "asgi-request") return;
  requestChain = requestChain.then(
    () => processSingleAsgiRequest(msg),
    () => processSingleAsgiRequest(msg)
  );
});
"""


def _pack_backend_zip(zip_path: Path) -> int:
    count = 0
    with tempfile.TemporaryDirectory(prefix="skape_wheels_") as whl_dir:
        subprocess.run(
            [
                sys.executable,
                "-m",
                "pip",
                "download",
                "--no-deps",
                "--only-binary=:all:",
                "--dest",
                whl_dir,
                *PINNED_PURE_WHEELS,
            ],
            check=True,
            stdout=subprocess.DEVNULL,
        )

        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
            # 1. Módulos do projeto (app/ e core/)
            for pkg_name in ("app", "core"):
                pkg_dir = ROOT_DIR / pkg_name
                for root, dirs, files in os.walk(pkg_dir):
                    dirs[:] = [d for d in dirs if d not in EXCLUDED_DIRS]
                    root_path = Path(root)
                    for fname in sorted(files):
                        fpath = root_path / fname
                        if fpath.suffix.lower() in EXCLUDED_SUFFIXES:
                            continue
                        rel = fpath.relative_to(ROOT_DIR).as_posix()
                        zf.write(fpath, arcname=rel)
                        count += 1

            # 2. Wheels Pure-Python fixadas em vendor/ (zero dependência de PyPI em runtime)
            seen_arcnames: set[str] = set()
            for whl_file in sorted(Path(whl_dir).glob("*.whl")):
                with zipfile.ZipFile(whl_file, "r") as wzf:
                    for item in wzf.infolist():
                        if item.is_dir() or item.filename.endswith(tuple(EXCLUDED_SUFFIXES)):
                            continue
                        arc = f"vendor/{item.filename}"
                        if arc in seen_arcnames:
                            continue
                        seen_arcnames.add(arc)
                        zf.writestr(arc, wzf.read(item.filename))
                        count += 1
    return count


def build() -> None:
    if DIST_DIR.exists():
        shutil.rmtree(DIST_DIR)
    shutil.copytree(FRONTEND_DIR, DIST_DIR)

    # Desativar processamento Jekyll no GitHub Pages
    (DIST_DIR / ".nojekyll").write_text("", encoding="utf-8")

    # Injetar favicon SVG inline + pyodide-bridge.js no topo do <head> do frontend real
    index_path = DIST_DIR / "index.html"
    html = index_path.read_text(encoding="utf-8")
    favicon_tag = (
        '  <link rel="icon" href="data:image/svg+xml,'
        '%3Csvg xmlns=%27http://www.w3.org/2000/svg%27 viewBox=%270 0 32 32%27%3E'
        '%3Crect width=%2732%27 height=%2732%27 rx=%276%27 fill=%27%230f172a%27/%3E'
        '%3Cpath d=%27M16 5L27 11.5V20.5L16 27L5 20.5V11.5L16 5Z%27 fill=%27%2338bdf8%27/%3E'
        '%3C/svg%3E" />\n'
    )
    bridge_tag = favicon_tag + f'  <script src="./pyodide-bridge.js?v={BUILD_TAG}"></script>\n'
    if "pyodide-bridge.js" not in html:
        if "<head>" in html:
            html = html.replace("<head>", "<head>\n" + bridge_tag, 1)
        else:
            html = bridge_tag + html
    index_path.write_text(html, encoding="utf-8")

    # Gravar bridge e worker WebAssembly
    (DIST_DIR / "pyodide-bridge.js").write_text(
        PYODIDE_BRIDGE_JS.replace("__BUILD_TAG__", BUILD_TAG),
        encoding="utf-8",
    )
    (DIST_DIR / "pyodide-worker.js").write_text(
        PYODIDE_WORKER_JS.replace("__BUILD_TAG__", BUILD_TAG),
        encoding="utf-8",
    )

    # Empacotar backend Python completo (app/ + core/)
    zip_path = DIST_DIR / "skape-backend.zip"
    file_count = _pack_backend_zip(zip_path)
    zip_kb = zip_path.stat().st_size / 1024.0
    print(
        f"[Skape WASM Build] dist-pages/ pronto: {file_count} modulos Python empacotados "
        f"em skape-backend.zip ({zip_kb:.1f} KB)."
    )


if __name__ == "__main__":
    build()
