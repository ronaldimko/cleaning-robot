#include "web_server.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_http_server.h>
#include <esp_system.h>
#include <esp_err.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/queue.h"

namespace {

httpd_handle_t httpServer = nullptr;
char accessPassword[24] = {0};

portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;
WebTelemetrySnapshot latestTelemetry{};
bool telemetryAvailable = false;

QueueHandle_t calibrationCommandQueue = nullptr;
portMUX_TYPE calibrationCommandMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t nextCalibrationRequestId = 0;
uint32_t activeCalibrationRequestId = 0;
bool calibrationCommandBusy = false;
bool calibrationCommandSuccess = false;
char calibrationCommandMessage[112] = "Ожидание команды.";

static const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="ru">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <meta name="theme-color" content="#101827">
  <title>Гусеничная платформа — сервис</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #0b1220;
      --panel: #151f30;
      --panel2: #1b2940;
      --text: #eef4ff;
      --muted: #9aabc2;
      --line: #2d3b52;
      --accent: #63a6ff;
      --ok: #34d399;
      --bad: #fb7185;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      min-height: 100vh;
      padding: 24px 16px 40px;
      background: radial-gradient(ellipse at top, #182943 0, var(--bg) 58%);
      color: var(--text);
      font: 16px/1.5 system-ui, -apple-system, "Segoe UI", sans-serif;
    }
    main { width: min(760px, 100%); margin: 0 auto; }
    header { margin: 8px 0 22px; }
    .eyebrow {
      color: var(--accent);
      font-size: 12px;
      font-weight: 700;
      letter-spacing: .12em;
      text-transform: uppercase;
    }
    h1 { margin: 7px 0 5px; font-size: clamp(25px, 6vw, 34px); line-height: 1.15; }
    .subtitle { color: var(--muted); margin: 0; }
    .card {
      background: linear-gradient(145deg, var(--panel), #111b2a);
      border: 1px solid var(--line);
      border-radius: 18px;
      padding: 19px;
      margin: 13px 0;
      box-shadow: 0 12px 30px rgba(0,0,0,.18);
    }
    .card h2 { margin: 0 0 15px; font-size: 17px; }
    .statusline { display: flex; align-items: center; gap: 10px; }
    .dot {
      width: 10px; height: 10px; border-radius: 50%;
      background: var(--muted); box-shadow: 0 0 0 5px rgba(154,171,194,.10);
      flex: 0 0 auto;
    }
    .dot.ok { background: var(--ok); box-shadow: 0 0 0 5px rgba(52,211,153,.12); }
    .dot.bad { background: var(--bad); box-shadow: 0 0 0 5px rgba(251,113,133,.12); }
    .status-title { font-weight: 700; }
    .muted { color: var(--muted); font-size: 13px; }
    .grid { display: grid; grid-template-columns: repeat(2, minmax(0,1fr)); gap: 10px; }
    .metric { background: var(--panel2); border: 1px solid var(--line); border-radius: 13px; padding: 13px; min-width: 0; }
    .metric-label { color: var(--muted); font-size: 12px; }
    .metric-value { margin-top: 4px; font-size: 17px; font-weight: 700; overflow-wrap: anywhere; }
    .notice {
      border-left: 3px solid var(--accent);
      background: rgba(99,166,255,.08);
      border-radius: 8px;
      padding: 12px 14px;
      color: #d8e7ff;
      font-size: 14px;
    }
    .channel {
      background: var(--panel2);
      border: 1px solid var(--line);
      border-radius: 13px;
      padding: 13px;
      min-width: 0;
    }
    .channel-head, .channel-data {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
    }
    .channel-name { font-weight: 700; font-size: 14px; }
    .pill {
      border-radius: 999px;
      padding: 3px 8px;
      background: rgba(154,171,194,.12);
      color: var(--muted);
      font-size: 11px;
      white-space: nowrap;
    }
    .pill.ok { background: rgba(52,211,153,.12); color: var(--ok); }
    .pill.bad { background: rgba(251,113,133,.12); color: var(--bad); }
    .channel-data { margin-top: 9px; font-size: 12px; color: var(--muted); }
    .channel-data strong { color: var(--text); font-size: 13px; font-variant-numeric: tabular-nums; }
    .axis-track {
      position: relative;
      height: 9px;
      margin: 13px 0 7px;
      background: #26354b;
      border-radius: 99px;
      overflow: hidden;
    }
    .axis-center {
      position: absolute;
      z-index: 2;
      left: 50%;
      top: 0;
      bottom: 0;
      width: 2px;
      background: #d5e3f5;
      opacity: .8;
    }
    .axis-fill {
      position: absolute;
      left: 50%;
      top: 0;
      bottom: 0;
      width: 0;
      background: var(--accent);
      border-radius: 99px;
    }
    .channel-value {
      font-size: 18px;
      font-weight: 750;
      font-variant-numeric: tabular-nums;
    }
    .state-grid { display: grid; grid-template-columns: repeat(2,minmax(0,1fr)); gap: 9px; }
    .state-box { background: var(--panel2); border: 1px solid var(--line); border-radius: 12px; padding: 11px; }
    .button-row { display: grid; grid-template-columns: repeat(2,minmax(0,1fr)); gap: 9px; margin-top: 10px; }
    .btn {
      width: 100%; border: 1px solid var(--line); border-radius: 11px; padding: 11px 12px;
      background: var(--panel2); color: var(--text); font: inherit; font-size: 13px; font-weight: 700;
      cursor: pointer; min-height: 43px;
    }
    .btn.primary { background: #24518a; border-color: #3c78bd; }
    .btn.danger { background: rgba(251,113,133,.10); border-color: rgba(251,113,133,.35); color: #ffc2cc; }
    .btn:disabled { opacity: .42; cursor: not-allowed; }
    .cal-message {
      padding: 11px 12px; margin-top: 12px; border-radius: 10px;
      background: var(--panel2); color: var(--muted); font-size: 13px;
    }
    .cal-message.ok { color: var(--ok); }
    .cal-message.bad { color: var(--bad); }
    .axis-settings { margin-top: 12px; display: grid; grid-template-columns: 1fr; gap: 9px; }
    .axis-setting {
      display: grid; grid-template-columns: minmax(0,1fr) auto auto; align-items: center; gap: 8px;
      background: var(--panel2); border: 1px solid var(--line); border-radius: 12px; padding: 11px;
    }
    .axis-caption { min-width: 0; }
    .axis-range { color: var(--muted); font-size: 11px; overflow-wrap: anywhere; }
    .axis-input {
      width: 72px; min-height: 36px; border: 1px solid var(--line); border-radius: 8px;
      background: #0e1828; color: var(--text); padding: 5px 7px; font: inherit; font-size: 13px;
    }
    .axis-check { display: flex; align-items: center; gap: 5px; color: var(--muted); font-size: 11px; }
    .axis-apply { grid-column: 1 / -1; }
    footer { color: var(--muted); font-size: 12px; text-align: center; padding: 14px 8px; }
    @media (max-width: 420px) {
      body { padding: 17px 12px 30px; }
      .card { padding: 15px; }
      .grid { gap: 8px; }
      .metric { padding: 11px; }
    }
  </style>
</head>
<body>
<main>
  <header>
    <div class="eyebrow">Сервисная панель ESP32</div>
    <h1>Гусеничная платформа</h1>
    <p class="subtitle">Локальная настройка и диагностика</p>
  </header>

  <section class="card">
    <div class="statusline">
      <span class="dot" id="statusDot"></span>
      <div>
        <div class="status-title" id="connectionState">Проверка связи…</div>
        <div class="muted" id="connectionHint">Получаем ответ от контроллера</div>
      </div>
    </div>
  </section>

  <section class="card">
    <h2>Подключение</h2>
    <div class="grid">
      <div class="metric">
        <div class="metric-label">Wi-Fi сеть</div>
        <div class="metric-value" id="ssid">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">Адрес панели</div>
        <div class="metric-value" id="ip">—</div>
      </div>
    </div>
  </section>

  <section class="card">
    <h2>Контроллер ESP32</h2>
    <div class="grid">
      <div class="metric">
        <div class="metric-label">Время работы</div>
        <div class="metric-value" id="uptime">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">Подключено устройств</div>
        <div class="metric-value" id="clients">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">Свободная память</div>
        <div class="metric-value" id="heap">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">Версия интерфейса</div>
        <div class="metric-value" id="version">—</div>
      </div>
    </div>
  </section>

  <section class="card">
    <h2>Радиоканалы CH1–CH4</h2>
    <div class="state-grid" style="margin-bottom:11px">
      <div class="state-box">
        <div class="metric-label">Калибровка</div>
        <div class="metric-value" id="calibrationState">Ожидание</div>
      </div>
      <div class="state-box">
        <div class="metric-label">Общее разрешение</div>
        <div class="metric-value" id="safetyState">DISARM</div>
      </div>
    </div>
    <div class="grid">
      <div class="channel">
        <div class="channel-head"><span class="channel-name">CH1 · Поворот</span><span class="pill" id="ch1state">Ожидание</span></div>
        <div class="channel-data"><span>PWM</span><strong id="ch1pulse">— мкс</strong></div>
        <div class="channel-data"><span>Возраст сигнала</span><strong id="ch1age">— мс</strong></div>
        <div class="axis-track"><div class="axis-center"></div><div class="axis-fill" id="ch1bar"></div></div>
        <div class="channel-data"><span>Команда</span><strong class="channel-value" id="ch1value">UNCAL</strong></div>
      </div>
      <div class="channel">
        <div class="channel-head"><span class="channel-name">CH2 · Движение</span><span class="pill" id="ch2state">Ожидание</span></div>
        <div class="channel-data"><span>PWM</span><strong id="ch2pulse">— мкс</strong></div>
        <div class="channel-data"><span>Возраст сигнала</span><strong id="ch2age">— мс</strong></div>
        <div class="axis-track"><div class="axis-center"></div><div class="axis-fill" id="ch2bar"></div></div>
        <div class="channel-data"><span>Команда</span><strong class="channel-value" id="ch2value">UNCAL</strong></div>
      </div>
      <div class="channel">
        <div class="channel-head"><span class="channel-name">CH3 · Щётка</span><span class="pill" id="ch3state">Ожидание</span></div>
        <div class="channel-data"><span>PWM</span><strong id="ch3pulse">— мкс</strong></div>
        <div class="channel-data"><span>Возраст сигнала</span><strong id="ch3age">— мс</strong></div>
        <div class="axis-track"><div class="axis-center"></div><div class="axis-fill" id="ch3bar"></div></div>
        <div class="channel-data"><span>Команда</span><strong class="channel-value" id="ch3value">UNCAL</strong></div>
      </div>
      <div class="channel">
        <div class="channel-head"><span class="channel-name">CH4 · Актуатор</span><span class="pill" id="ch4state">Ожидание</span></div>
        <div class="channel-data"><span>PWM</span><strong id="ch4pulse">— мкс</strong></div>
        <div class="channel-data"><span>Возраст сигнала</span><strong id="ch4age">— мс</strong></div>
        <div class="axis-track"><div class="axis-center"></div><div class="axis-fill" id="ch4bar"></div></div>
        <div class="channel-data"><span>Команда</span><strong class="channel-value" id="ch4value">UNCAL</strong></div>
      </div>
    </div>
    <p class="muted" id="telemetryTime" style="margin:12px 0 0">Ожидание данных радиоприёмника…</p>
  </section>

  <section class="card">
    <h2>Калибровка радиоуправления</h2>
    <div class="notice">
      Перед началом отключите силовое питание контроллеров двигателей и актуатора.
      Во время калибровочных команд ESP32 снимает ARM, выключает SSR, отключает актуатор и записывает нулевые задания во все DAC.
    </div>
    <div class="button-row">
      <button class="btn primary" id="calCenter" onclick="sendCalibrationCommand('/api/calibration/center')">1. Измерить центр</button>
      <button class="btn" id="calRangeStart" onclick="sendCalibrationCommand('/api/calibration/range/start')">2. Начать сбор диапазонов</button>
      <button class="btn" id="calRangeStop" onclick="sendCalibrationCommand('/api/calibration/range/stop')">3. Завершить проверку</button>
      <button class="btn primary" id="calSave" onclick="sendCalibrationCommand('/api/calibration/save')">Сохранить калибровку</button>
    </div>
    <div class="cal-message" id="calOperationMessage">Ожидание состояния калибровки…</div>
    <div class="state-grid" style="margin-top:10px">
      <div class="state-box">
        <div class="metric-label">Центр измерен</div>
        <div class="metric-value" id="centersState">Нет</div>
      </div>
      <div class="state-box">
        <div class="metric-label">Сбор диапазонов</div>
        <div class="metric-value" id="rangeState">Не активен</div>
      </div>
      <div class="state-box">
        <div class="metric-label">Состояние сохранения</div>
        <div class="metric-value" id="saveState">Не готово</div>
      </div>
    </div>
    <div class="axis-settings">
      <div class="axis-setting">
        <div class="axis-caption"><div class="channel-name">CH1 · Поворот</div><div class="axis-range" id="axis1range">Диапазон не измерен</div></div>
        <input class="axis-input" type="number" id="db1" min="0" max="0.20" step="0.01" value="0.04" aria-label="Deadband CH1">
        <label class="axis-check"><input type="checkbox" id="inv1"> INV</label>
        <button class="btn axis-apply" id="apply1" onclick="applyAxisSettings(1)">Применить CH1</button>
      </div>
      <div class="axis-setting">
        <div class="axis-caption"><div class="channel-name">CH2 · Движение</div><div class="axis-range" id="axis2range">Диапазон не измерен</div></div>
        <input class="axis-input" type="number" id="db2" min="0" max="0.20" step="0.01" value="0.04" aria-label="Deadband CH2">
        <label class="axis-check"><input type="checkbox" id="inv2"> INV</label>
        <button class="btn axis-apply" id="apply2" onclick="applyAxisSettings(2)">Применить CH2</button>
      </div>
      <div class="axis-setting">
        <div class="axis-caption"><div class="channel-name">CH3 · Щётка</div><div class="axis-range" id="axis3range">Диапазон не измерен</div></div>
        <input class="axis-input" type="number" id="db3" min="0.25" max="0.40" step="0.01" value="0.25" aria-label="Deadband CH3">
        <label class="axis-check"><input type="checkbox" id="inv3"> INV</label>
        <button class="btn axis-apply" id="apply3" onclick="applyAxisSettings(3)">Применить CH3</button>
      </div>
      <div class="axis-setting">
        <div class="axis-caption"><div class="channel-name">CH4 · Актуатор</div><div class="axis-range" id="axis4range">Диапазон не измерен</div></div>
        <input class="axis-input" type="number" id="db4" min="0" max="0.20" step="0.01" value="0.04" aria-label="Deadband CH4">
        <label class="axis-check"><input type="checkbox" id="inv4"> INV</label>
        <button class="btn axis-apply" id="apply4" onclick="applyAxisSettings(4)">Применить CH4</button>
      </div>
    </div>
    <div class="button-row">
      <button class="btn danger" id="calReset" onclick="sendCalibrationCommand('/api/calibration/reset', true)">Сбросить калибровку</button>
    </div>
    <p class="muted" style="margin:11px 0 0">
      CH1, CH2 и CH4: Deadband 0.00–0.20. CH3: 0.25–0.40.
      После применения параметров нажмите «Сохранить калибровку».
    </p>
  </section>

  <section class="card">
    <h2>Текущий этап</h2>
    <div class="notice">
      В браузере доступны просмотр радиоканалов, диагностика и мастер калибровки. Движением платформы по-прежнему управляет радиопередатчик.
      После начала калибровки выходы остаются заблокированными до успешного сохранения нового профиля.
    </div>
  </section>

  <footer>Гусеничная платформа · локальный режим · интернет не требуется</footer>
</main>

<script>
  const el = (id) => document.getElementById(id);

  function formatUptime(ms) {
    const total = Math.floor(ms / 1000);
    const days = Math.floor(total / 86400);
    const hours = Math.floor((total % 86400) / 3600);
    const minutes = Math.floor((total % 3600) / 60);
    const seconds = total % 60;
    return (days ? days + " д " : "") +
      String(hours).padStart(2, "0") + ":" +
      String(minutes).padStart(2, "0") + ":" +
      String(seconds).padStart(2, "0");
  }

  async function refreshStatus() {
    try {
      const response = await fetch("/api/status", { cache: "no-store" });
      if (!response.ok) throw new Error("HTTP " + response.status);
      const data = await response.json();
      if (!data.ok) throw new Error("Контроллер вернул ошибку");

      el("statusDot").className = "dot ok";
      el("connectionState").textContent = "Связь с ESP32 установлена";
      el("connectionHint").textContent = "Данные обновляются автоматически";
      el("ssid").textContent = data.ssid;
      el("ip").textContent = data.ip;
      el("uptime").textContent = formatUptime(data.uptime_ms);
      el("clients").textContent = String(data.clients);
      el("heap").textContent = Math.round(data.free_heap / 1024) + " КБ";
      el("version").textContent = data.web_version;
    } catch (error) {
      el("statusDot").className = "dot bad";
      el("connectionState").textContent = "Нет связи с контроллером";
      el("connectionHint").textContent = "Проверьте Wi-Fi и обновите страницу";
    }
  }

  async function refreshTelemetry() {
    try {
      const response = await fetch("/api/telemetry", { cache: "no-store" });
      if (!response.ok) throw new Error("HTTP " + response.status);
      const data = await response.json();
      if (!data.ok || !data.available) throw new Error("Телеметрия ещё не опубликована");

      el("calibrationState").textContent = data.calibration_ready ? "ГОТОВА" : "НЕ ВЫПОЛНЕНА";
      el("safetyState").textContent = data.armed ? "ARMED" : "DISARM";
      el("safetyState").style.color = data.armed ? "var(--ok)" : "var(--muted)";

      data.channels.forEach((channel) => {
        const prefix = "ch" + channel.id;
        const state = el(prefix + "state");
        el(prefix + "pulse").textContent = channel.pulse_us + " мкс";
        el(prefix + "age").textContent = channel.age_ms + " мс";

        if (!channel.signal_valid) {
          state.textContent = "Нет сигнала";
          state.className = "pill bad";
        } else if (!channel.calibrated_valid) {
          state.textContent = "PWM OK · UNCAL";
          state.className = "pill";
        } else {
          state.textContent = "Сигнал OK";
          state.className = "pill ok";
        }

        if (channel.calibrated_valid && Number.isFinite(channel.value)) {
          const value = Math.max(-1, Math.min(1, channel.value));
          const fill = el(prefix + "bar");
          fill.style.left = (value < 0 ? 50 + value * 50 : 50) + "%";
          fill.style.width = (Math.abs(value) * 50) + "%";
          el(prefix + "value").textContent = (value > 0 ? "+" : "") + value.toFixed(3);
        } else {
          el(prefix + "bar").style.width = "0";
          el(prefix + "bar").style.left = "50%";
          el(prefix + "value").textContent = "UNCAL";
        }
      });

      el("telemetryTime").textContent =
        "Обновление ESP32: " + data.updated_ms + " мс от запуска · обновление панели 4 раза/с";
    } catch (error) {
      el("telemetryTime").textContent = "Нет актуальной телеметрии: " + error.message;
      for (let i = 1; i <= 4; i++) {
        const state = el("ch" + i + "state");
        if (state) {
          state.textContent = "Нет данных";
          state.className = "pill bad";
        }
      }
    }
  }

  async function sendCalibrationCommand(path, confirmReset) {
    if (confirmReset && !window.confirm("Удалить сохранённую калибровку? Для работы потребуется выполнить её заново.")) return;
    try {
      const response = await fetch(path, { method: "POST", cache: "no-store" });
      const raw = await response.text();
      let data = {};
      try { data = raw ? JSON.parse(raw) : {}; }
      catch (_) { data = { error: raw }; }
      if (!response.ok || !data.ok) {
        throw new Error(data.error || raw || ("HTTP " + response.status));
      }
      el("calOperationMessage").className = "cal-message";
      el("calOperationMessage").textContent = "Команда принята. Запрос №" + data.request_id;
      await refreshCalibrationState();
    } catch (error) {
      el("calOperationMessage").className = "cal-message bad";
      el("calOperationMessage").textContent = "Ошибка: " + error.message;
    }
  }

  async function applyAxisSettings(channel) {
    const deadband = Number.parseFloat(el("db" + channel).value);
    const inverted = el("inv" + channel).checked;
    if (!Number.isFinite(deadband)) {
      el("calOperationMessage").className = "cal-message bad";
      el("calOperationMessage").textContent = "Введите корректное значение Deadband.";
      return;
    }
    try {
      const query = new URLSearchParams({
        channel: String(channel),
        deadband: String(deadband),
        inverted: inverted ? "1" : "0"
      });
      await sendCalibrationCommand("/api/calibration/axis?" + query.toString());
    } catch (error) {
      el("calOperationMessage").className = "cal-message bad";
      el("calOperationMessage").textContent = "Ошибка применения параметров: " + error.message;
    }
  }

  async function refreshCalibrationState() {
    try {
      const response = await fetch("/api/calibration/state", { cache: "no-store" });
      if (!response.ok) throw new Error("HTTP " + response.status);
      const data = await response.json();
      if (!data.ok) throw new Error("Ошибка состояния калибровки");

      el("centersState").textContent = data.centers_set ? "Готов" : "Не измерен";
      el("rangeState").textContent = data.range_capturing ? "Идёт сбор" : "Не активен";
      el("saveState").textContent = data.pending_save
        ? "Не сохранено · ARM заблокирован"
        : (data.calibration_ready ? "Профиль сохранён" : "Нет готового профиля");

      const message = data.busy ? "Выполняется: " + data.message : data.message;
      el("calOperationMessage").textContent = message;
      el("calOperationMessage").className = "cal-message" +
        (data.busy ? "" : (data.last_success ? " ok" : (data.request_id ? " bad" : "")));

      data.axes.forEach((axis) => {
        const id = axis.id;
        el("axis" + id + "range").textContent = data.calibration_ready
          ? "MIN " + axis.min_us + " · CENTER " + axis.center_us + " · MAX " + axis.max_us
          : (data.centers_set ? "Центр " + axis.center_us + " мкс · крайние ещё не измерены"
                              : "Диапазон не измерен");
        if (el("db" + id).dataset.initialized !== "1") {
          el("db" + id).value = axis.deadband.toFixed(2);
          el("inv" + id).checked = axis.inverted;
          el("db" + id).dataset.initialized = "1";
          el("inv" + id).dataset.initialized = "1";
        }
      });

      const busy = data.busy;
      el("calCenter").disabled = busy;
      el("calRangeStart").disabled = busy || !data.centers_set || data.range_capturing;
      el("calRangeStop").disabled = busy || !data.range_capturing;
      el("calSave").disabled = busy || !data.calibration_ready;
      el("calReset").disabled = busy;
      for (let i = 1; i <= 4; i++) {
        el("db" + i).disabled = busy || !data.calibration_ready;
        el("inv" + i).disabled = busy || !data.calibration_ready;
        el("apply" + i).disabled = busy || !data.calibration_ready;
      }
    } catch (error) {
      el("calOperationMessage").className = "cal-message bad";
      el("calOperationMessage").textContent = "Не удалось получить состояние калибровки: " + error.message;
    }
  }

  refreshStatus();
  refreshTelemetry();
  refreshCalibrationState();
  setInterval(refreshStatus, 2000);
  setInterval(refreshTelemetry, 250);
  setInterval(refreshCalibrationState, 700);
</script>
</body>
</html>
)HTML";

esp_err_t indexHandler(httpd_req_t* request) {
    httpd_resp_set_type(request, "text/html; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    httpd_resp_set_hdr(request, "X-Content-Type-Options", "nosniff");
    return httpd_resp_send(request, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

esp_err_t telemetryHandler(httpd_req_t* request) {
    WebTelemetrySnapshot snapshot{};
    bool available = false;

    portENTER_CRITICAL(&telemetryMux);
    snapshot = latestTelemetry;
    available = telemetryAvailable;
    portEXIT_CRITICAL(&telemetryMux);

    char values[4][16];
    for (uint8_t i = 0; i < 4; ++i) {
        if (snapshot.channels[i].calibratedValid &&
            isfinite(snapshot.channels[i].normalizedValue)) {
            snprintf(values[i], sizeof(values[i]), "%.3f",
                     static_cast<double>(snapshot.channels[i].normalizedValue));
        } else {
            strcpy(values[i], "null");
        }
    }

    char json[1024];
    const int written = snprintf(
        json, sizeof(json),
        "{\"ok\":true,\"available\":%s,\"updated_ms\":%lu,"
        "\"calibration_ready\":%s,\"all_channels_valid\":%s,\"armed\":%s,"
        "\"channels\":["
        "{\"id\":1,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s},"
        "{\"id\":2,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s},"
        "{\"id\":3,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s},"
        "{\"id\":4,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s}]}",

        available ? "true" : "false",
        static_cast<unsigned long>(snapshot.updatedAtMs),
        snapshot.calibrationReady ? "true" : "false",
        snapshot.allChannelsValid ? "true" : "false",
        snapshot.armed ? "true" : "false",

        snapshot.channels[0].pulseUs, static_cast<unsigned long>(snapshot.channels[0].ageMs),
        snapshot.channels[0].signalValid ? "true" : "false",
        snapshot.channels[0].calibratedValid ? "true" : "false", values[0],

        snapshot.channels[1].pulseUs, static_cast<unsigned long>(snapshot.channels[1].ageMs),
        snapshot.channels[1].signalValid ? "true" : "false",
        snapshot.channels[1].calibratedValid ? "true" : "false", values[1],

        snapshot.channels[2].pulseUs, static_cast<unsigned long>(snapshot.channels[2].ageMs),
        snapshot.channels[2].signalValid ? "true" : "false",
        snapshot.channels[2].calibratedValid ? "true" : "false", values[2],

        snapshot.channels[3].pulseUs, static_cast<unsigned long>(snapshot.channels[3].ageMs),
        snapshot.channels[3].signalValid ? "true" : "false",
        snapshot.channels[3].calibratedValid ? "true" : "false", values[3]);

    if (written <= 0 || written >= static_cast<int>(sizeof(json))) {
        httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "Telemetry serialization failed");
        return ESP_FAIL;
    }

    httpd_resp_set_type(request, "application/json; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, json, written);
}

esp_err_t statusHandler(httpd_req_t* request) {
    const IPAddress ip = WiFi.softAPIP();
    char json[256];

    const int written = snprintf(
        json,
        sizeof(json),
        "{\"ok\":true,\"device\":\"Crawler\",\"ssid\":\"%s\","
        "\"ip\":\"%u.%u.%u.%u\",\"uptime_ms\":%lu,"
        "\"clients\":%u,\"free_heap\":%lu,\"web_version\":\"%s\"}",
        Config::WEB_AP_SSID,
        static_cast<unsigned int>(ip[0]),
        static_cast<unsigned int>(ip[1]),
        static_cast<unsigned int>(ip[2]),
        static_cast<unsigned int>(ip[3]),
        static_cast<unsigned long>(millis()),
        static_cast<unsigned int>(WiFi.softAPgetStationNum()),
        static_cast<unsigned long>(ESP.getFreeHeap()),
        Config::WEB_UI_VERSION);

    if (written <= 0 || written >= static_cast<int>(sizeof(json))) {
        httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "Status serialization failed");
        return ESP_FAIL;
    }

    httpd_resp_set_type(request, "application/json; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, json, written);
}


bool requestHasPanelOrigin(httpd_req_t* request) {
    char origin[64] = {0};
    if (httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof(origin)) != ESP_OK) {
        return false;
    }
    return strcmp(origin, "http://192.168.4.1") == 0;
}

esp_err_t sendHttpError(httpd_req_t* request, const char* status, const char* message) {
    httpd_resp_set_status(request, status);
    httpd_resp_set_type(request, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(request, message);
}

esp_err_t enqueueCalibrationCommand(httpd_req_t* request,
                                    WebCalibrationCommand command) {
    if (!requestHasPanelOrigin(request)) {
        return sendHttpError(request, "403 Forbidden",
                             "Calibration commands are accepted only from the local service page.");
    }
    if (calibrationCommandQueue == nullptr) {
        return sendHttpError(request, "503 Service Unavailable",
                             "Calibration queue is not available.");
    }

    portENTER_CRITICAL(&calibrationCommandMux);
    if (calibrationCommandBusy) {
        portEXIT_CRITICAL(&calibrationCommandMux);
        return sendHttpError(request, "409 Conflict",
                             "Another calibration command is still running.");
    }

    ++nextCalibrationRequestId;
    if (nextCalibrationRequestId == 0) ++nextCalibrationRequestId;
    command.requestId = nextCalibrationRequestId;
    activeCalibrationRequestId = command.requestId;
    calibrationCommandBusy = true;
    calibrationCommandSuccess = false;
    snprintf(calibrationCommandMessage, sizeof(calibrationCommandMessage),
             "Команда поставлена в очередь.");
    portEXIT_CRITICAL(&calibrationCommandMux);

    if (xQueueSend(calibrationCommandQueue, &command, 0) != pdTRUE) {
        portENTER_CRITICAL(&calibrationCommandMux);
        if (activeCalibrationRequestId == command.requestId) {
            calibrationCommandBusy = false;
            snprintf(calibrationCommandMessage, sizeof(calibrationCommandMessage),
                     "Очередь занята. Повторите запрос.");
        }
        portEXIT_CRITICAL(&calibrationCommandMux);
        return sendHttpError(request, "503 Service Unavailable",
                             "Calibration command queue is full.");
    }

    char response[96];
    const int length = snprintf(response, sizeof(response),
                                "{\"ok\":true,\"request_id\":%lu}",
                                static_cast<unsigned long>(command.requestId));
    httpd_resp_set_type(request, "application/json; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, response, length);
}

bool queryValue(httpd_req_t* request,
                const char* key,
                char* value,
                size_t valueSize) {
    const size_t queryLength = httpd_req_get_url_query_len(request);
    if (queryLength == 0 || queryLength >= 128) return false;

    char query[128] = {0};
    if (httpd_req_get_url_query_str(request, query, sizeof(query)) != ESP_OK) {
        return false;
    }
    return httpd_query_key_value(query, key, value, valueSize) == ESP_OK;
}

bool parseChannel(httpd_req_t* request, uint8_t& channel) {
    char value[8] = {0};
    if (!queryValue(request, "channel", value, sizeof(value))) return false;
    char* end = nullptr;
    const long parsed = strtol(value, &end, 10);
    if (end == value || *end != '\0' || parsed < 1 || parsed > 4) return false;
    channel = static_cast<uint8_t>(parsed);
    return true;
}

esp_err_t centerCommandHandler(httpd_req_t* request) {
    WebCalibrationCommand command{};
    command.type = WebCalibrationCommandType::CENTER;
    return enqueueCalibrationCommand(request, command);
}

esp_err_t rangeStartCommandHandler(httpd_req_t* request) {
    WebCalibrationCommand command{};
    command.type = WebCalibrationCommandType::RANGE_START;
    return enqueueCalibrationCommand(request, command);
}

esp_err_t rangeStopCommandHandler(httpd_req_t* request) {
    WebCalibrationCommand command{};
    command.type = WebCalibrationCommandType::RANGE_STOP;
    return enqueueCalibrationCommand(request, command);
}

esp_err_t saveCalibrationCommandHandler(httpd_req_t* request) {
    WebCalibrationCommand command{};
    command.type = WebCalibrationCommandType::SAVE;
    return enqueueCalibrationCommand(request, command);
}

esp_err_t resetCalibrationCommandHandler(httpd_req_t* request) {
    WebCalibrationCommand command{};
    command.type = WebCalibrationCommandType::RESET;
    return enqueueCalibrationCommand(request, command);
}

esp_err_t setAxisCommandHandler(httpd_req_t* request) {
    WebCalibrationCommand command{};
    command.type = WebCalibrationCommandType::SET_AXIS;

    if (!requestHasPanelOrigin(request)) {
        return sendHttpError(request, "403 Forbidden",
                             "Calibration commands are accepted only from the local service page.");
    }
    if (!parseChannel(request, command.channel)) {
        return sendHttpError(request, "400 Bad Request", "Некорректный номер канала.");
    }

    char deadbandText[24] = {0};
    char invertedText[8] = {0};
    if (!queryValue(request, "deadband", deadbandText, sizeof(deadbandText)) ||
        !queryValue(request, "inverted", invertedText, sizeof(invertedText))) {
        return sendHttpError(request, "400 Bad Request", "Не заданы Deadband и инверсия.");
    }

    char* end = nullptr;
    command.deadband = strtof(deadbandText, &end);
    if (end == deadbandText || *end != '\0' || !isfinite(command.deadband)) {
        return sendHttpError(request, "400 Bad Request", "Некорректное значение Deadband.");
    }
    if (strcmp(invertedText, "0") == 0) {
        command.inverted = false;
    } else if (strcmp(invertedText, "1") == 0) {
        command.inverted = true;
    } else {
        return sendHttpError(request, "400 Bad Request", "Инверсия должна быть 0 или 1.");
    }

    const float minDb = command.channel == 3 ? 0.25f : 0.0f;
    const float maxDb = command.channel == 3 ? 0.40f : 0.20f;
    if (command.deadband < minDb || command.deadband > maxDb) {
        return sendHttpError(request, "400 Bad Request",
                             "Deadband вне допустимого диапазона для выбранного канала.");
    }
    return enqueueCalibrationCommand(request, command);
}

esp_err_t calibrationStateHandler(httpd_req_t* request) {
    WebTelemetrySnapshot snapshot{};
    bool available = false;
    bool busy = false;
    bool success = false;
    uint32_t requestId = 0;
    char message[112] = {0};

    portENTER_CRITICAL(&telemetryMux);
    snapshot = latestTelemetry;
    available = telemetryAvailable;
    portEXIT_CRITICAL(&telemetryMux);

    portENTER_CRITICAL(&calibrationCommandMux);
    busy = calibrationCommandBusy;
    success = calibrationCommandSuccess;
    requestId = activeCalibrationRequestId;
    snprintf(message, sizeof(message), "%s", calibrationCommandMessage);
    portEXIT_CRITICAL(&calibrationCommandMux);

    char json[1024];
    const int written = snprintf(
        json, sizeof(json),
        "{\"ok\":true,\"available\":%s,\"calibration_ready\":%s,"
        "\"centers_set\":%s,\"range_capturing\":%s,\"pending_save\":%s,\"busy\":%s,"
        "\"last_success\":%s,\"request_id\":%lu,\"message\":\"%s\","
        "\"axes\":["
        "{\"id\":1,\"min_us\":%u,\"center_us\":%u,\"max_us\":%u,\"deadband\":%.3f,\"inverted\":%s},"
        "{\"id\":2,\"min_us\":%u,\"center_us\":%u,\"max_us\":%u,\"deadband\":%.3f,\"inverted\":%s},"
        "{\"id\":3,\"min_us\":%u,\"center_us\":%u,\"max_us\":%u,\"deadband\":%.3f,\"inverted\":%s},"
        "{\"id\":4,\"min_us\":%u,\"center_us\":%u,\"max_us\":%u,\"deadband\":%.3f,\"inverted\":%s}]}",

        available ? "true" : "false",
        snapshot.calibrationReady ? "true" : "false",
        snapshot.centersSet ? "true" : "false",
        snapshot.rangeCapturing ? "true" : "false",
        snapshot.calibrationPendingSave ? "true" : "false",
        busy ? "true" : "false",
        success ? "true" : "false",
        static_cast<unsigned long>(requestId),
        message,

        snapshot.axes[0].minUs, snapshot.axes[0].centerUs, snapshot.axes[0].maxUs,
        static_cast<double>(snapshot.axes[0].deadband), snapshot.axes[0].inverted ? "true" : "false",
        snapshot.axes[1].minUs, snapshot.axes[1].centerUs, snapshot.axes[1].maxUs,
        static_cast<double>(snapshot.axes[1].deadband), snapshot.axes[1].inverted ? "true" : "false",
        snapshot.axes[2].minUs, snapshot.axes[2].centerUs, snapshot.axes[2].maxUs,
        static_cast<double>(snapshot.axes[2].deadband), snapshot.axes[2].inverted ? "true" : "false",
        snapshot.axes[3].minUs, snapshot.axes[3].centerUs, snapshot.axes[3].maxUs,
        static_cast<double>(snapshot.axes[3].deadband), snapshot.axes[3].inverted ? "true" : "false");

    if (written <= 0 || written >= static_cast<int>(sizeof(json))) {
        httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "Calibration state serialization failed");
        return ESP_FAIL;
    }

    httpd_resp_set_type(request, "application/json; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, json, written);
}

} // namespace

void webServerUpdateTelemetry(const WebTelemetrySnapshot& snapshot) {
    portENTER_CRITICAL(&telemetryMux);
    latestTelemetry = snapshot;
    telemetryAvailable = true;
    portEXIT_CRITICAL(&telemetryMux);
}

bool webServerTakeCalibrationCommand(WebCalibrationCommand& command) {
    return calibrationCommandQueue != nullptr &&
           xQueueReceive(calibrationCommandQueue, &command, 0) == pdTRUE;
}

void webServerReportCalibrationCommand(uint32_t requestId,
                                       bool success,
                                       const char* message) {
    portENTER_CRITICAL(&calibrationCommandMux);
    if (activeCalibrationRequestId == requestId) {
        calibrationCommandBusy = false;
        calibrationCommandSuccess = success;
        snprintf(calibrationCommandMessage, sizeof(calibrationCommandMessage),
                 "%s", message != nullptr ? message : "Команда завершена.");
    }
    portEXIT_CRITICAL(&calibrationCommandMux);
}

void webServerDisable() {
    // В штатном варианте функция вызывается при загрузке без сервисной перемычки.
    // Также корректно останавливает сервер, если её вызовут после его запуска.
    if (httpServer != nullptr) {
        const esp_err_t stopResult = httpd_stop(httpServer);
        httpServer = nullptr;
        if (stopResult != ESP_OK) {
            Serial.printf("Предупреждение: ошибка остановки HTTP-сервера: %s\n",
                          esp_err_to_name(stopResult));
        }
    }

    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    Serial.println("Сервисный Wi-Fi отключён.");
}

bool webServerBegin() {
    if (httpServer != nullptr) {
        Serial.println("Веб-сервер уже запущен.");
        return true;
    }

    if (calibrationCommandQueue == nullptr) {
        calibrationCommandQueue = xQueueCreate(1, sizeof(WebCalibrationCommand));
        if (calibrationCommandQueue == nullptr) {
            Serial.println("ОШИБКА: не удалось создать очередь калибровочных команд.");
            return false;
        }
    }

    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);

    const IPAddress apIp(192, 168, 4, 1);
    const IPAddress gateway(192, 168, 4, 1);
    const IPAddress subnet(255, 255, 255, 0);

    if (!WiFi.softAPConfig(apIp, gateway, subnet)) {
        Serial.println("ОШИБКА: не удалось настроить IP точки доступа Wi-Fi.");
        WiFi.mode(WIFI_OFF);
        return false;
    }

    // Пароль создаётся заново при каждом запуске. Он не хранится в открытом
    // виде в репозитории и выводится в Serial Monitor для локального доступа.
    const uint32_t randomHigh = esp_random();
    const uint32_t randomLow = esp_random();
    snprintf(accessPassword,
             sizeof(accessPassword),
             "CR-%08lX%08lX",
             static_cast<unsigned long>(randomHigh),
             static_cast<unsigned long>(randomLow));

    if (!WiFi.softAP(Config::WEB_AP_SSID,
                     accessPassword,
                     Config::WEB_AP_CHANNEL,
                     false,
                     Config::WEB_AP_MAX_CLIENTS)) {
        Serial.println("ОШИБКА: ESP32 не смогла запустить точку доступа Wi-Fi.");
        WiFi.mode(WIFI_OFF);
        return false;
    }

    httpd_config_t serverConfig = HTTPD_DEFAULT_CONFIG();
    serverConfig.server_port = Config::WEB_HTTP_PORT;
    serverConfig.stack_size = 6144;
    serverConfig.max_uri_handlers = 16;
    serverConfig.lru_purge_enable = true;
    serverConfig.recv_wait_timeout = 2;
    serverConfig.send_wait_timeout = 2;

    const esp_err_t startResult = httpd_start(&httpServer, &serverConfig);
    if (startResult != ESP_OK) {
        httpServer = nullptr;
        Serial.printf("ОШИБКА запуска HTTP-сервера: %s\n", esp_err_to_name(startResult));
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
        return false;
    }

    httpd_uri_t indexUri = {};
    indexUri.uri = "/";
    indexUri.method = HTTP_GET;
    indexUri.handler = indexHandler;
    indexUri.user_ctx = nullptr;

    httpd_uri_t statusUri = {};
    statusUri.uri = "/api/status";
    statusUri.method = HTTP_GET;
    statusUri.handler = statusHandler;
    statusUri.user_ctx = nullptr;

    httpd_uri_t telemetryUri = {};
    telemetryUri.uri = "/api/telemetry";
    telemetryUri.method = HTTP_GET;
    telemetryUri.handler = telemetryHandler;
    telemetryUri.user_ctx = nullptr;

    httpd_uri_t calibrationStateUri = {};
    calibrationStateUri.uri = "/api/calibration/state";
    calibrationStateUri.method = HTTP_GET;
    calibrationStateUri.handler = calibrationStateHandler;
    calibrationStateUri.user_ctx = nullptr;

    httpd_uri_t centerUri = {};
    centerUri.uri = "/api/calibration/center";
    centerUri.method = HTTP_POST;
    centerUri.handler = centerCommandHandler;
    centerUri.user_ctx = nullptr;

    httpd_uri_t rangeStartUri = {};
    rangeStartUri.uri = "/api/calibration/range/start";
    rangeStartUri.method = HTTP_POST;
    rangeStartUri.handler = rangeStartCommandHandler;
    rangeStartUri.user_ctx = nullptr;

    httpd_uri_t rangeStopUri = {};
    rangeStopUri.uri = "/api/calibration/range/stop";
    rangeStopUri.method = HTTP_POST;
    rangeStopUri.handler = rangeStopCommandHandler;
    rangeStopUri.user_ctx = nullptr;

    httpd_uri_t saveUri = {};
    saveUri.uri = "/api/calibration/save";
    saveUri.method = HTTP_POST;
    saveUri.handler = saveCalibrationCommandHandler;
    saveUri.user_ctx = nullptr;

    httpd_uri_t resetUri = {};
    resetUri.uri = "/api/calibration/reset";
    resetUri.method = HTTP_POST;
    resetUri.handler = resetCalibrationCommandHandler;
    resetUri.user_ctx = nullptr;

    httpd_uri_t axisUri = {};
    axisUri.uri = "/api/calibration/axis";
    axisUri.method = HTTP_POST;
    axisUri.handler = setAxisCommandHandler;
    axisUri.user_ctx = nullptr;

    httpd_uri_t* routes[] = {
        &indexUri, &statusUri, &telemetryUri, &calibrationStateUri,
        &centerUri, &rangeStartUri, &rangeStopUri, &saveUri, &resetUri, &axisUri
    };

    esp_err_t registerResult = ESP_OK;
    for (httpd_uri_t* route : routes) {
        registerResult = httpd_register_uri_handler(httpServer, route);
        if (registerResult != ESP_OK) break;
    }

    if (registerResult != ESP_OK) {
        Serial.printf("ОШИБКА регистрации веб-маршрута: %s\n", esp_err_to_name(registerResult));
        httpd_stop(httpServer);
        httpServer = nullptr;
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
        return false;
    }

    const IPAddress actualIp = WiFi.softAPIP();
    Serial.println();
    Serial.println("Локальная веб-панель запущена.");
    Serial.printf("Wi-Fi SSID: %s\n", Config::WEB_AP_SSID);
    Serial.printf("Wi-Fi пароль: %s\n", accessPassword);
    Serial.printf("Адрес панели: http://%u.%u.%u.%u/\n",
                  static_cast<unsigned int>(actualIp[0]),
                  static_cast<unsigned int>(actualIp[1]),
                  static_cast<unsigned int>(actualIp[2]),
                  static_cast<unsigned int>(actualIp[3]));
    Serial.println("Пароль Wi-Fi генерируется заново при каждом включении ESP32.");
    Serial.println("Веб-панель: телеметрия CH1-CH4, мастер калибровки и настройки каналов.");
    Serial.println();

    return true;
}
