"use strict";

const elemento = id => document.getElementById(id);
const formato = new Intl.NumberFormat("es-ES", { maximumFractionDigits: 2 });
const tiempo = new Intl.NumberFormat("es-ES", { minimumFractionDigits: 1, maximumFractionDigits: 1 });
const nombres = { taller: "Taller", pasillos: "Pasillos" };
const nombresBanco = { plano: "Suelo plano", rampa: "Rampa de 12°", resalto: "Resalto de 22 mm", adherencia: "Baja adherencia" };
const capas = [
  ["odom", "#ff91a9", [4, 3]],
  ["real", "#ffc078", []],
  ["slam", "#53ead0", []],
];
const mapa = elemento("mapa");
const ctx = mapa.getContext("2d");
const historial = elemento("historial");
const cursor = elemento("tiempo");
const botonPlay = elemento("reproducir");
const aviso = elemento("aviso");
let modelo = null;
let seleccion = new URLSearchParams(location.search).get("mision") || "";
let fotograma = null;
let reproduccion = null;
let ocupado = false;
let alerta = "";
let consulta = false;

function seleccionar(id) {
  seleccion = id;
  const url = new URL(location.href);
  if (id) url.searchParams.set("mision", id);
  else url.searchParams.delete("mision");
  history.replaceState(null, "", url);
}

async function api(url, opciones = {}) {
  const respuesta = await fetch(url, { cache: "no-store", ...opciones });
  if (!respuesta.ok) {
    const fallo = await respuesta.json().catch(() => ({}));
    throw new Error(typeof fallo.detail === "string" ? fallo.detail : "No se pudo completar la operación.");
  }
  return respuesta.json();
}

function modeloNombre(datos) {
  return `${"Trail 4"} ${datos.motor === "mujoco" ? "3D" : "2D"}`;
}

async function verBanco() {
  const datos = await api("/api/banco3d").catch(() => []);
  const filas = Object.entries(nombresBanco).map(([pista, titulo]) => {
    const fila = document.createElement("tr");
    const ensayos = datos.filter(d => d.robot === "trail4" && d.pista === pista);
    for (const valor of [titulo, `${ensayos.filter(d => d.exito).length} / ${ensayos.length}`]) {
      const td = document.createElement("td");
      td.textContent = valor;
      fila.append(td);
    }
    return fila;
  });
  elemento("banco").hidden = !datos.length;
  elemento("filas-banco").replaceChildren(...filas);
}

function fase(nombre) {
  if (nombre === "levantamiento") return "Levantamiento guiado";
  return nombre?.startsWith("objetivo_") ? `Navegación · objetivo ${nombre.split("_")[1]}` : "Preparando sensores";
}

function dibujar() {
  const { width, height } = mapa.getBoundingClientRect();
  const dpi = window.devicePixelRatio || 1;
  mapa.width = Math.round(width * dpi);
  mapa.height = Math.round(height * dpi);
  ctx.setTransform(dpi, 0, 0, dpi, 0, 0);
  ctx.clearRect(0, 0, width, height);
  if (!modelo?.datos?.mapa) return;
  const datos = modelo.datos;
  const mundo = modelo.mundo;
  const escala = Math.min((width - 56) / mundo.ancho, (height - 44) / mundo.alto);
  const origen = [(width - mundo.ancho * escala) / 2, (height + mundo.alto * escala) / 2];
  const px = x => origen[0] + x * escala;
  const py = y => origen[1] - y * escala;
  const celdas = datos.mapa;
  const dx = mundo.ancho / celdas[0].length;
  const dy = mundo.alto / celdas.length;
  ctx.fillStyle = "#263735";
  ctx.fillRect(px(0), py(mundo.alto), mundo.ancho * escala, mundo.alto * escala);
  for (const [i, fila] of celdas.entries()) {
    for (const [j, celda] of fila.entries()) {
      if (celda < 0) continue;
      ctx.fillStyle = celda >= 65 ? "#d9e3da" : "#182b29";
      ctx.fillRect(px(j * dx), py((i + 1) * dy), dx * escala + .35, dy * escala + .35);
    }
  }
  ctx.strokeStyle = "#415652";
  ctx.lineWidth = .7;
  ctx.font = "11px system-ui";
  ctx.fillStyle = "#a3bbb2";
  for (let x = 0; x <= mundo.ancho; x++) {
    ctx.beginPath(); ctx.moveTo(px(x), py(0)); ctx.lineTo(px(x), py(mundo.alto)); ctx.stroke();
    ctx.fillText(`${x}`, px(x) - 3, py(0) + 15);
  }
  for (let y = 0; y <= mundo.alto; y++) {
    ctx.beginPath(); ctx.moveTo(px(0), py(y)); ctx.lineTo(px(mundo.ancho), py(y)); ctx.stroke();
    ctx.fillText(`${y}`, px(0) - 16, py(y) + 4);
  }
  ctx.fillText("m", px(mundo.ancho) + 11, py(0) + 15);
  for (const [i, [x, y]] of datos.objetivos.entries()) {
    ctx.fillStyle = "#152e29";
    ctx.strokeStyle = "#d7c99a";
    ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(px(x), py(y), 8, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.fillStyle = "#ece3c8";
    ctx.textAlign = "center"; ctx.fillText(`${i + 1}`, px(x), py(y) + 4); ctx.textAlign = "start";
  }
  const registro = datos.traza || [];
  const limite = Math.min(fotograma ?? registro.length - 1, registro.length - 1);
  if (limite < 0) return;
  ctx.save();
  ctx.beginPath(); ctx.rect(px(0), py(mundo.alto), mundo.ancho * escala, mundo.alto * escala); ctx.clip();
  for (const [clave, color, estilo] of capas) {
    if (!elemento(`c-${clave}`).checked) continue;
    ctx.lineWidth = clave === "slam" ? 2 : 1.5;
    ctx.strokeStyle = color;
    ctx.setLineDash(estilo);
    ctx.beginPath();
    for (let i = 0; i <= limite; i++) {
      const [x, y] = registro[i][clave];
      if (i === 0) ctx.moveTo(px(x), py(y));
      else ctx.lineTo(px(x), py(y));
    }
    ctx.stroke();
    ctx.setLineDash([]);
    const [x, y, yaw] = registro[limite][clave];
    ctx.save(); ctx.translate(px(x), py(y)); ctx.rotate(-yaw);
    ctx.fillStyle = color; ctx.beginPath(); ctx.moveTo(7, 0); ctx.lineTo(-5, 5);
    ctx.lineTo(-3, 0); ctx.lineTo(-5, -5); ctx.closePath(); ctx.fill(); ctx.restore();
  }
  ctx.restore();
}

function completarVista() {
  const datos = modelo?.datos;
  const registro = datos?.traza || [];
  const resultados = datos?.resultados || [];
  const activa = modelo?.activo === datos?.id && Boolean(datos);
  const idx = Math.min(fotograma ?? registro.length - 1, registro.length - 1);
  const actual = registro[idx];
  elemento("sin-mapa").hidden = Boolean(datos?.mapa);
  cursor.disabled = idx < 0 || activa;
  cursor.max = Math.max(0, registro.length - 1);
  cursor.value = Math.max(0, idx);
  botonPlay.disabled = idx < 0 || activa;
  const transcurrido = actual ? actual.t_s - registro[0].t_s : 0;
  elemento("marca-tiempo").textContent = `${tiempo.format(transcurrido)} s`;
  elemento("estado").textContent = datos?.estado || "Espera";
  elemento("estado").dataset.estado = datos?.estado || "";
  const escena = datos ? `${modeloNombre(datos)} · ${nombres[datos.escenario]} · Semilla ${datos.semilla} · Mapa ${activa ? "en directo" : "registrado"}` : "Mapa de ocupación";
  elemento("escena-actual").textContent = escena;
  elemento("fase").textContent = datos ? (actual ? fase(actual.fase) : "Preparando sensores") : "A la espera de una misión";
  elemento("contactos").textContent = actual?.contactos ?? datos?.contactos ?? "—";
  elemento("alcanzados").textContent = datos ? `${resultados.filter(r => r.exito).length} / ${datos.objetivos.length}` : "—";
  elemento("error-medio").textContent = resultados.length
    ? `${formato.format(resultados.reduce((suma, r) => suma + r.error_final_m, 0) * 100 / resultados.length)} cm` : "—";
  elemento("f1").textContent = datos?.metricas_mapa ? formato.format(datos.metricas_mapa.f1) : "—";
  aviso.textContent = alerta || datos?.error || "";
  aviso.hidden = !aviso.textContent;
  elemento("iniciar").disabled = Boolean(modelo?.activo) || ocupado;
  elemento("detener").disabled = !modelo?.activo || ocupado || modelo.historial.some(r => r.id === modelo.activo && r.estado === "deteniendo");

  elemento("resultados").hidden = !resultados.length;
  const filas = resultados.map((resultado, i) => {
    const fila = document.createElement("tr");
    for (const valor of [`${i + 1}`, resultado.exito ? "Alcanzado" : "Fuera de tolerancia",
      `${formato.format(resultado.error_final_m * 100)} cm`, `${tiempo.format(resultado.tiempo_sim_s)} s`]) {
      const celda = document.createElement("td");
      celda.textContent = valor;
      fila.append(celda);
    }
    return fila;
  });
  elemento("filas").replaceChildren(...filas);
  dibujar();
}

function pausa() {
  if (reproduccion !== null) clearInterval(reproduccion);
  reproduccion = null;
  botonPlay.textContent = "Reproducir";
}

async function refrescar() {
  if (consulta) return;
  consulta = true;
  const consultada = seleccion;
  try {
    const siguiente = await api(`/api/estado${consultada ? `?id=${encodeURIComponent(consultada)}` : ""}`);
    if (seleccion !== consultada) return;
    if (modelo?.datos?.id !== siguiente.datos?.id) { pausa(); fotograma = null; }
    modelo = siguiente;
    if (seleccion && !modelo.datos) { seleccionar(""); return; }
    const items = [new Option("Última misión", "")];
    for (const r of modelo.historial) {
      items.push(new Option(`${modeloNombre(r)} · ${nombres[r.escenario]} · ${r.semilla} · ${r.estado}`, r.id));
    }
    if (historial.innerHTML !== items.map(item => item.outerHTML).join("")) historial.replaceChildren(...items);
    historial.value = seleccion;
  } catch (error) {
    alerta = error.message;
  } finally {
    consulta = false;
    completarVista();
  }
}

async function accion(url, opciones) {
  ocupado = true; alerta = ""; completarVista();
  try {
    const resultado = await api(url, opciones);
    if (resultado.id) seleccionar(resultado.id);
    pausa(); fotograma = null;
  } catch (error) {
    alerta = error.message;
  } finally {
    ocupado = false;
    await refrescar();
  }
}

elemento("mision").addEventListener("submit", evento => {
  evento.preventDefault();
  const [robot, motor] = elemento("robot").value.split(":");
  accion("/api/mision", {
    method: "POST", headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ robot, motor, escenario: elemento("escenario").value, semilla: Number(elemento("semilla").value) }),
  });
});
elemento("detener").addEventListener("click", () => accion("/api/mision", { method: "DELETE" }));
historial.addEventListener("change", () => { seleccionar(historial.value); alerta = ""; refrescar(); });
cursor.addEventListener("input", () => { pausa(); fotograma = Number(cursor.value); completarVista(); });
botonPlay.addEventListener("click", () => {
  if (reproduccion !== null) { pausa(); return; }
  const longitud = modelo?.datos?.traza?.length || 0;
  if (!longitud) return;
  if (fotograma === null || fotograma >= longitud - 1) fotograma = 0;
  botonPlay.textContent = "Pausar";
  reproduccion = setInterval(() => {
    fotograma = Math.min(fotograma + 1, longitud - 1);
    completarVista();
    if (fotograma >= longitud - 1) pausa();
  }, 50);
});
for (const [clave] of capas) elemento(`c-${clave}`).addEventListener("change", dibujar);
new ResizeObserver(dibujar).observe(mapa);
refrescar();
verBanco();
setInterval(() => { if (!ocupado) refrescar(); }, 950);
