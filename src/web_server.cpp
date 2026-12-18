#include "web_server.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_http_server.h>
#include <esp_err.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#include "config.h"
#include "terminal_output.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/queue.h"

namespace {

httpd_handle_t httpServer = nullptr;

portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;
WebTelemetrySnapshot latestTelemetry{};
bool telemetryAvailable = false;

QueueHandle_t calibrationCommandQueue = nullptr;
portMUX_TYPE calibrationCommandMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t nextCalibrationRequestId = 0;
uint32_t activeCalibrationRequestId = 0;
bool calibrationCommandBusy = false;
bool calibrationCommandSuccess = false;
char calibrationCommandMessage[192] = "Ожидание команды.";

static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="theme-color" content="#061426">
<title>ООО БИД — Гусеничная платформа</title>
<style>
:root{color-scheme:dark;--bg:#06111f;--panel:#0c2035;--panel2:#102943;--line:#234969;--text:#edf6ff;--muted:#9bb6ce;--dim:#6e8ca8;--blue:#168cff;--cyan:#13c9ed;--green:#27df81;--orange:#ffad36;--purple:#b47aff;--red:#ff647c;--radius:18px;--shadow:0 16px 42px rgba(0,0,0,.26)}
*{box-sizing:border-box}html{scroll-behavior:smooth}
body{margin:0;min-height:100vh;min-height:100dvh;background:radial-gradient(ellipse at 75% -10%,rgba(15,110,190,.23),transparent 42%),radial-gradient(ellipse at 0% 95%,rgba(0,173,236,.09),transparent 32%),var(--bg);color:var(--text);font:15px/1.5 Inter,"Segoe UI",Roboto,Arial,sans-serif}
button,input{font:inherit}button,a,input{-webkit-tap-highlight-color:transparent}a{color:inherit;text-decoration:none}
button:focus-visible,a:focus-visible,input:focus-visible{outline:2px solid var(--cyan);outline-offset:3px}
.topbar{min-height:88px;display:flex;align-items:center;gap:22px;padding:13px clamp(16px,3vw,40px);border-bottom:1px solid rgba(55,121,171,.45);background:linear-gradient(100deg,rgba(8,31,55,.98),rgba(4,17,33,.98));box-shadow:0 8px 28px rgba(0,0,0,.2)}
.brand{display:flex;align-items:center;gap:12px;min-width:max-content}.brand-mark{width:46px;height:46px;display:grid;place-items:center;border-radius:14px;color:#fff;font-size:25px;font-weight:850;background:linear-gradient(145deg,#168cff,#0753a8);box-shadow:0 0 24px rgba(22,140,255,.24)}
.brand-name{font-size:clamp(19px,2vw,26px);font-weight:850;letter-spacing:.035em;white-space:nowrap}.brand-rule{width:1px;min-height:42px;align-self:stretch;background:#326184}
.product-title{min-width:0}.product-title h1{margin:0;font-size:clamp(19px,2vw,26px);line-height:1.2;letter-spacing:-.025em}.product-title p{margin:5px 0 0;color:var(--muted);font-size:13px}
.topbar-spacer{flex:1}.topbar-device{display:flex;align-items:center;gap:9px;padding:8px 12px;border:1px solid rgba(94,153,197,.4);border-radius:12px;color:#d5e9fb;background:rgba(13,43,70,.65);font-size:12px;white-space:nowrap}
.device-icon{color:var(--cyan);font-size:19px}.version{padding:7px 10px;border:1px solid #315d80;border-radius:10px;color:#b8d6ef;font-size:11px;white-space:nowrap}
.app-layout{width:min(1840px,100%);margin:0 auto;padding:20px clamp(12px,2vw,30px) 30px;display:grid;grid-template-columns:200px minmax(0,1fr);align-items:start;gap:18px}
.sidebar{position:sticky;top:14px;display:flex;flex-direction:column;gap:7px;padding:8px;border:1px solid rgba(45,100,145,.45);border-radius:18px;background:linear-gradient(180deg,rgba(9,29,49,.94),rgba(5,20,36,.96));box-shadow:var(--shadow)}
.nav-link{display:flex;align-items:center;gap:11px;min-height:46px;padding:10px 12px;border-radius:11px;color:#a9c3d9;font-size:13px;font-weight:700}.nav-link:hover{color:white;background:rgba(32,116,181,.16)}
.nav-link.active{color:white;background:linear-gradient(100deg,#087de2,#07519c);box-shadow:0 7px 20px rgba(0,111,218,.24)}.nav-icon{width:22px;text-align:center;color:#57bfff;font-size:18px}.nav-link.active .nav-icon{color:white}
.sidebar-note{margin-top:12px;padding:12px;border-top:1px solid rgba(55,111,153,.35);color:var(--dim);font-size:10px}
.main-content{min-width:0;display:flex;flex-direction:column;gap:16px}.panel{min-width:0;border:1px solid rgba(52,105,148,.56);border-radius:var(--radius);background:linear-gradient(145deg,rgba(13,35,57,.97),rgba(7,23,40,.99));box-shadow:var(--shadow)}
.panel-head{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:15px 18px 12px;border-bottom:1px solid rgba(57,105,144,.27)}.panel-head h2{margin:0;font-size:17px;font-weight:780;letter-spacing:-.02em}.panel-kicker{color:var(--dim);font-size:10px}
.status-strip{display:grid;grid-template-columns:minmax(200px,1.2fr) minmax(145px,.8fr) minmax(155px,.8fr);align-items:center;gap:0;padding:12px 16px;background:linear-gradient(110deg,rgba(9,34,56,.98),rgba(7,26,45,.98))}
.status-main,.status-cell{display:flex;align-items:center;gap:10px;min-width:0}.status-cell{padding-left:17px;margin-left:14px;border-left:1px solid rgba(67,119,158,.45);color:var(--muted);font-size:12px}.status-cell strong{color:#eef7ff;font-weight:700}
.status-dot{width:11px;height:11px;border-radius:50%;flex:0 0 auto;background:#6c8295;box-shadow:0 0 0 5px rgba(108,130,149,.1)}.status-dot.ok{background:var(--green);box-shadow:0 0 0 5px rgba(39,223,129,.12),0 0 15px rgba(39,223,129,.35)}.status-dot.bad{background:var(--red);box-shadow:0 0 0 5px rgba(255,100,124,.12)}
.status-title{color:#f5faff;font-weight:780;font-size:13px}.status-hint{color:var(--muted);font-size:10px}.status-symbol{color:var(--cyan);font-size:18px}
.channels-panel{padding:16px}.section-title-row{display:flex;align-items:baseline;justify-content:space-between;gap:12px;margin:0 2px 12px}.section-title-row h2{margin:0;font-size:17px}.section-title-row span{color:var(--dim);font-size:10px}
.channel-grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:11px}.channel-card{--channel-color:var(--cyan);min-width:0;padding:14px;border:1px solid rgba(19,201,237,.5);border-radius:15px;background:radial-gradient(circle at 100% 0%,rgba(19,201,237,.1),transparent 42%),linear-gradient(145deg,#102b46,#091b2e);box-shadow:inset 0 1px rgba(255,255,255,.035),0 8px 20px rgba(0,0,0,.16)}
.channel-card.ch1{--channel-color:#14c7ed;border-color:rgba(20,199,237,.48)}.channel-card.ch2{--channel-color:#31dd83;border-color:rgba(49,221,131,.42);background:radial-gradient(circle at 100% 0%,rgba(49,221,131,.1),transparent 42%),linear-gradient(145deg,#102b3b,#091b2e)}
.channel-card.ch3{--channel-color:#ffad36;border-color:rgba(255,173,54,.42);background:radial-gradient(circle at 100% 0%,rgba(255,173,54,.1),transparent 42%),linear-gradient(145deg,#302a27,#0b1b2b)}
.channel-card.ch4{--channel-color:#b47aff;border-color:rgba(180,122,255,.42);background:radial-gradient(circle at 100% 0%,rgba(180,122,255,.1),transparent 42%),linear-gradient(145deg,#28243d,#091b2e)}
.channel-card.ch7{--channel-color:#67a8ff;border-color:rgba(103,168,255,.42);background:radial-gradient(circle at 100% 0%,rgba(103,168,255,.1),transparent 42%),linear-gradient(145deg,#172b49,#091b2e)}
.channel-card.ch8{--channel-color:#27df81;border-color:rgba(39,223,129,.42);background:radial-gradient(circle at 100% 0%,rgba(39,223,129,.1),transparent 42%),linear-gradient(145deg,#102f34,#091b2e)}
.axis-track.linear .axis-center{display:none}.axis-track.linear .axis-fill{left:0;border-radius:99px}
.diagnostic-grid{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:10px;padding:13px 16px}
.diagnostic-card{min-width:0;padding:12px;border:1px solid rgba(55,103,143,.42);border-radius:12px;background:rgba(10,29,48,.82)}
.diagnostic-title{color:#eaf5ff;font-size:12px;font-weight:850}.diagnostic-subtitle{margin-top:3px;color:var(--dim);font-size:10px}
.diagnostic-value{margin-top:10px;color:#dcefff;font-size:18px;font-weight:850;font-variant-numeric:tabular-nums}
.diag-state{display:inline-flex;align-items:center;margin-top:8px;padding:4px 8px;border-radius:99px;background:rgba(143,173,198,.12);color:var(--muted);font-size:9px;font-weight:800}
.diag-state.ok{color:#6df0a9;background:rgba(39,223,129,.13)}.diag-state.bad{color:#ff9aaa;background:rgba(255,100,124,.13)}
.dac-meter{height:7px;margin-top:8px;border-radius:99px;background:#203d59;overflow:hidden}.dac-meter span{display:block;height:100%;width:0;background:var(--green);border-radius:99px}
.safety-diagnostics{margin:0 16px 15px;padding:13px;border:1px solid rgba(55,103,143,.42);border-radius:12px;background:rgba(8,25,42,.8)}
.safety-diagnostics h3{margin:0 0 8px;color:#eaf5ff;font-size:13px}.safety-diagnostics p{margin:0;color:var(--muted);font-size:11px}
.safety-diagnostics .reason-list{margin:7px 0 0;padding-left:18px;color:#ffb8c2;font-size:11px}
@media(max-width:1280px){.app-layout{grid-template-columns:170px minmax(0,1fr);gap:13px;padding-inline:13px}.channel-grid{grid-template-columns:repeat(2,minmax(0,1fr))}.diagnostic-grid{grid-template-columns:repeat(2,minmax(0,1fr))}
.channel-top{display:flex;align-items:flex-start;justify-content:space-between;gap:7px}.channel-label{display:flex;align-items:center;gap:8px;min-width:0}
.channel-symbol{width:35px;height:35px;display:grid;place-items:center;flex:0 0 auto;border-radius:10px;background:rgba(19,201,237,.12);color:var(--channel-color);font-size:20px;font-weight:850}
.channel-name{color:#f2f8ff;font-size:14px;font-weight:850}.channel-function{color:var(--muted);font-size:10px}
.pill{padding:4px 7px;border-radius:99px;white-space:nowrap;color:var(--muted);background:rgba(143,173,198,.12);font-size:9px}.pill.ok{color:#6df0a9;background:rgba(39,223,129,.13)}.pill.bad{color:#ff9aaa;background:rgba(255,100,124,.13)}
.pulse-block{margin-top:11px;display:flex;align-items:baseline;justify-content:space-between;gap:7px}.metric-label{color:var(--dim);font-size:10px}.pulse-value{color:white;font-size:22px;font-weight:850;font-variant-numeric:tabular-nums;letter-spacing:-.03em}
.axis-track{position:relative;height:9px;margin:12px 0 7px;background:#203d59;border:1px solid rgba(111,155,190,.18);border-radius:99px;overflow:visible}.axis-center{position:absolute;z-index:2;top:-4px;bottom:-4px;left:50%;width:2px;border-radius:3px;background:#eaf7ff;box-shadow:0 0 8px rgba(255,255,255,.55)}
.axis-fill{position:absolute;left:50%;top:0;bottom:0;width:0;background:var(--channel-color);border-radius:99px;box-shadow:0 0 9px rgba(19,201,237,.3)}.range-labels{display:flex;justify-content:space-between;color:#8daac3;font-size:9px}
.command-line{display:flex;align-items:baseline;justify-content:space-between;gap:8px;margin-top:9px}.channel-value{color:var(--channel-color);font-size:13px;font-weight:850;font-variant-numeric:tabular-nums}
.channel-age{margin-top:8px;padding-top:8px;border-top:1px solid rgba(76,124,164,.25);color:var(--dim);font-size:9px}.channel-age strong{color:#c1d7e9;font-weight:700}
.work-grid{display:grid;grid-template-columns:minmax(0,1.7fr) minmax(260px,.85fr);align-items:stretch;gap:15px}.calibration-panel{padding:0;overflow:hidden}
.calibration-intro{margin:13px 16px 11px;padding:10px 12px;border-left:3px solid var(--cyan);border-radius:9px;background:rgba(20,140,212,.09);color:#bdd5e9;font-size:11px}
.calibration-list{padding:0 13px 14px;display:flex;flex-direction:column;gap:8px}
.axis-setting{display:grid;grid-template-columns:minmax(100px,1.1fr) repeat(3,minmax(55px,.62fr)) minmax(88px,.9fr) minmax(102px,1fr);align-items:center;gap:7px;padding:9px;border:1px solid rgba(55,103,143,.42);border-radius:12px;background:rgba(12,34,56,.78)}
.axis-caption{min-width:0}.axis-caption .channel-name{font-size:12px}.axis-range{color:var(--dim);font-size:9px;margin-top:3px}
.axis-value,.deadband-field{min-width:0;display:flex;flex-direction:column;gap:3px}.axis-value span,.deadband-field span{color:var(--dim);font-size:9px;font-weight:800;text-transform:uppercase;letter-spacing:.04em}
.axis-value strong{display:block;padding:7px 5px;text-align:center;border:1px solid #294d6b;border-radius:8px;background:#081a2b;color:#e8f5ff;font-size:11px;font-weight:750;font-variant-numeric:tabular-nums}
.axis-input{width:100%;min-height:34px;padding:5px 7px;border:1px solid #315777;border-radius:8px;background:#081a2b;color:#f4f9ff;font-size:12px}
.axis-actions{min-width:0;display:flex;flex-direction:column;align-items:stretch;gap:5px}.axis-check{display:flex;align-items:center;justify-content:center;gap:6px;color:#b5cde1;font-size:10px;white-space:nowrap}.axis-check input{accent-color:var(--blue);width:16px;height:16px}
.axis-apply{border:1px solid #296da6;border-radius:8px;padding:6px 7px;color:#d9efff;background:rgba(10,104,184,.24);font-size:10px;font-weight:800;cursor:pointer}.axis-apply:hover:not(:disabled){background:rgba(10,128,222,.4)}.axis-apply:disabled{opacity:.38;cursor:not-allowed}
.actions-panel{padding:0 14px 14px}.actions-panel .panel-head{margin:0 -14px 12px}.button-row{display:flex;flex-direction:column;gap:8px}
.action-button{width:100%;min-height:49px;display:flex;align-items:center;justify-content:flex-start;gap:11px;padding:11px 13px;border:1px solid #28577b;border-radius:11px;color:#f3f9ff;background:linear-gradient(110deg,#123c60,#0c2946);font-size:12px;font-weight:800;text-align:left;cursor:pointer;transition:transform .12s ease,filter .12s ease}
.action-button:hover:not(:disabled){filter:brightness(1.16);transform:translateY(-1px)}.action-button.primary{background:linear-gradient(110deg,#087bdb,#0755a6);border-color:#168de7}.action-button.success{background:linear-gradient(110deg,#087d46,#075b37);border-color:#15bb6b}.action-button.danger{background:rgba(124,34,54,.25);border-color:#773d50}.action-button:disabled{opacity:.38;cursor:not-allowed}
.action-icon{width:25px;text-align:center;font-size:20px}.cal-message{margin-top:11px;padding:10px;border:1px solid rgba(57,107,148,.4);border-radius:9px;background:rgba(5,20,34,.72);color:var(--muted);font-size:10px;overflow-wrap:anywhere}
.cal-message.ok{color:#69e9a4;border-color:rgba(39,223,129,.35)}.cal-message.bad{color:#ff9aaa;border-color:rgba(255,100,124,.35)}
.state-mini-grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:7px;margin-top:9px}.state-box{min-width:0;padding:8px;border:1px solid rgba(55,103,143,.4);border-radius:9px;background:rgba(10,29,48,.8)}
.state-box .metric-label{display:block;font-size:9px}.state-box .metric-value{margin-top:3px;font-size:11px;font-weight:800;overflow-wrap:anywhere}
.system-grid{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:9px;padding:13px 16px 15px}.system-metric{min-width:0;padding:11px;border:1px solid rgba(55,103,143,.4);border-radius:11px;background:rgba(10,29,48,.8)}
.system-metric .metric-label{font-size:9px}.system-metric .metric-value{margin-top:4px;font-size:13px;font-weight:800;overflow-wrap:anywhere;font-variant-numeric:tabular-nums}
.system-footer{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:9px;padding:10px 16px;border-top:1px solid rgba(55,103,143,.32);color:var(--muted);font-size:10px}.system-footer strong{color:#e4f3ff}
footer{padding:4px 6px 13px;color:#6686a1;text-align:center;font-size:10px}

@media(max-width:1280px){.app-layout{grid-template-columns:170px minmax(0,1fr);gap:13px;padding-inline:13px}.channel-grid{grid-template-columns:repeat(2,minmax(0,1fr))}.work-grid{grid-template-columns:minmax(0,1.35fr) minmax(235px,.85fr)}.axis-setting{grid-template-columns:minmax(95px,1.1fr) repeat(3,minmax(50px,.58fr)) minmax(82px,.85fr) minmax(95px,.9fr);gap:5px;padding:7px}}
@media(max-width:980px){.topbar{min-height:76px;gap:13px}.topbar-device{display:none}.app-layout{display:block;padding-top:12px}.sidebar{position:static;flex-direction:row;overflow-x:auto;margin-bottom:13px;padding:6px;gap:5px;scrollbar-width:thin}.nav-link{flex:1 0 auto;justify-content:center;min-height:42px;padding:8px 12px}.sidebar-note{display:none}.work-grid{grid-template-columns:1fr}.actions-panel{display:block}.actions-panel .button-row{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px}.system-grid{grid-template-columns:repeat(2,minmax(0,1fr))}}
@media(max-width:700px){.topbar{align-items:flex-start;flex-wrap:wrap;padding:12px 14px}.brand{gap:8px}.brand-mark{width:39px;height:39px;border-radius:11px;font-size:21px}.brand-name{font-size:18px}.brand-rule{min-height:34px}.product-title h1{font-size:16px}.product-title p{font-size:10px}.version{margin-left:auto}.app-layout{padding:10px 9px 20px}.nav-link{font-size:11px;gap:5px;padding:8px 9px}.nav-icon{width:auto;font-size:15px}.main-content{gap:11px}.status-strip{grid-template-columns:1fr;gap:8px;padding:11px 13px}.status-cell{margin:0;padding:7px 0 0 21px;border-left:0;border-top:1px solid rgba(67,119,158,.3)}.channels-panel{padding:12px}.channel-grid{grid-template-columns:1fr;gap:8px}.channel-card{padding:12px}.work-grid{gap:11px}.panel-head{padding:13px 13px 10px}.panel-head h2,.section-title-row h2{font-size:15px}.axis-setting{grid-template-columns:repeat(3,minmax(0,1fr));gap:7px}.axis-caption{grid-column:1/-1;padding-bottom:3px;border-bottom:1px solid rgba(55,103,143,.28)}.deadband-field{grid-column:1/2}.axis-actions{grid-column:2/-1;flex-direction:row;align-items:end;justify-content:space-between}.axis-check{min-height:34px;padding:0 6px}.axis-apply{min-height:34px;padding-inline:9px}.actions-panel .button-row{grid-template-columns:1fr}.action-button{min-height:46px}.system-grid{grid-template-columns:repeat(2,minmax(0,1fr));padding:11px}.diagnostic-grid{grid-template-columns:repeat(2,minmax(0,1fr));padding:10px}.safety-diagnostics{margin:0 10px 11px}.system-footer{padding:9px 11px}}
@media(max-width:380px){.diagnostic-grid{grid-template-columns:1fr}.brand-rule{display:none}.product-title{flex-basis:calc(100% - 55px)}.version{position:absolute;right:12px;top:15px}.topbar{padding-right:72px}.system-grid{gap:7px}.system-metric{padding:9px}}
</style>
</head>
<body>
<header class="topbar">
  <div class="brand"><div class="brand-mark" aria-hidden="true">Б</div><div class="brand-name">ООО БИД</div></div>
  <div class="brand-rule" aria-hidden="true"></div>
  <div class="product-title"><h1>Гусеничная платформа</h1><p>Обзор <span style="color:var(--blue)">•</span> Калибровка <span style="color:var(--blue)">•</span> Диагностика</p></div>
  <div class="topbar-spacer"></div><div class="topbar-device"><span class="device-icon">▰</span> Сервисная система ESP32</div><div class="version">WEB v1.10.0</div>
</header>
<div class="app-layout">
<nav class="sidebar" aria-label="Основная навигация">
  <a class="nav-link" href="#overview"><span class="nav-icon">◫</span>Обзор</a>
  <a class="nav-link active" href="#calibration"><span class="nav-icon">◎</span>Калибровка</a>
  <a class="nav-link" href="#diagnostics"><span class="nav-icon">▦</span>Диагностика</a>
  <a class="nav-link" href="#system"><span class="nav-icon">⚙</span>Система</a>
  <div class="sidebar-note">ООО БИД · Локальная сервисная панель<br>Подключение без интернета</div>
</nav>
<main class="main-content" id="overview">
  <section class="panel status-strip" aria-label="Состояние подключения">
    <div class="status-main"><span class="status-dot" id="statusDot"></span><div><div class="status-title" id="connectionState">Проверка связи…</div><div class="status-hint" id="connectionHint">Ожидание ответа ESP32</div></div></div>
    <div class="status-cell"><span class="status-symbol">◉</span><span>Калибровка: <strong id="calibrationState">Ожидание</strong></span></div>
    <div class="status-cell"><span class="status-symbol">◷</span><span>Работа: <strong id="uptime">—</strong></span></div>
  </section>

  <section class="panel channels-panel" aria-labelledby="channelsTitle">
    <div class="section-title-row"><h2 id="channelsTitle">Каналы управления</h2><span>Радиотелеметрия · обновление 4 раза/с</span></div>
    <div class="channel-grid">
      <article class="channel-card ch1"><div class="channel-top"><div class="channel-label"><span class="channel-symbol">⌖</span><div><div class="channel-name">CH1</div><div class="channel-function">Поворот</div></div></div><span class="pill" id="ch1state">Ожидание</span></div><div class="pulse-block"><span class="metric-label">PWM · мкс</span><strong class="pulse-value" id="ch1pulse">—</strong></div><div class="axis-track"><div class="axis-center"></div><div class="axis-fill" id="ch1bar"></div></div><div class="range-labels"><span>−100%</span><span>Нейтраль</span><span>+100%</span></div><div class="command-line"><span class="metric-label">Команда</span><strong class="channel-value" id="ch1value">UNCAL</strong></div><div class="channel-age">Возраст сигнала: <strong id="ch1age">— мс</strong></div></article>
      <article class="channel-card ch2"><div class="channel-top"><div class="channel-label"><span class="channel-symbol">↕</span><div><div class="channel-name">CH2</div><div class="channel-function">Движение</div></div></div><span class="pill" id="ch2state">Ожидание</span></div><div class="pulse-block"><span class="metric-label">PWM · мкс</span><strong class="pulse-value" id="ch2pulse">—</strong></div><div class="axis-track"><div class="axis-center"></div><div class="axis-fill" id="ch2bar"></div></div><div class="range-labels"><span>−100%</span><span>Нейтраль</span><span>+100%</span></div><div class="command-line"><span class="metric-label">Команда</span><strong class="channel-value" id="ch2value">UNCAL</strong></div><div class="channel-age">Возраст сигнала: <strong id="ch2age">— мс</strong></div></article>
      <article class="channel-card ch3"><div class="channel-top"><div class="channel-label"><span class="channel-symbol">≋</span><div><div class="channel-name">CH3</div><div class="channel-function">Щётка</div></div></div><span class="pill" id="ch3state">Ожидание</span></div><div class="pulse-block"><span class="metric-label">PWM · мкс</span><strong class="pulse-value" id="ch3pulse">—</strong></div><div class="axis-track"><div class="axis-center"></div><div class="axis-fill" id="ch3bar"></div></div><div class="range-labels"><span>−100%</span><span>Нейтраль</span><span>+100%</span></div><div class="command-line"><span class="metric-label">Команда</span><strong class="channel-value" id="ch3value">UNCAL</strong></div><div class="channel-age">Возраст сигнала: <strong id="ch3age">— мс</strong></div></article>
      <article class="channel-card ch4"><div class="channel-top"><div class="channel-label"><span class="channel-symbol">↔</span><div><div class="channel-name">CH4</div><div class="channel-function">Актуатор</div></div></div><span class="pill" id="ch4state">Ожидание</span></div><div class="pulse-block"><span class="metric-label">PWM · мкс</span><strong class="pulse-value" id="ch4pulse">—</strong></div><div class="axis-track"><div class="axis-center"></div><div class="axis-fill" id="ch4bar"></div></div><div class="range-labels"><span>−100%</span><span>Нейтраль</span><span>+100%</span></div><div class="command-line"><span class="metric-label">Команда</span><strong class="channel-value" id="ch4value">UNCAL</strong></div><div class="channel-age">Возраст сигнала: <strong id="ch4age">— мс</strong></div></article>
      <article class="channel-card ch7"><div class="channel-top"><div class="channel-label"><span class="channel-symbol">↻</span><div><div class="channel-name">CH7</div><div class="channel-function">Сервопривод · PWM GPIO36 · без калибровки</div></div></div><span class="pill" id="ch7state">Ожидание</span></div><div class="pulse-block"><span class="metric-label">PWM приёмника · мкс</span><strong class="pulse-value" id="ch7pulse">—</strong></div><div class="axis-track linear"><div class="axis-fill" id="ch7bar"></div></div><div class="range-labels"><span>0%</span><span>75%</span><span>150%</span></div><div class="command-line"><span class="metric-label">Уровень сигнала</span><strong class="channel-value" id="ch7value">—</strong></div><div class="channel-age">Возраст сигнала: <strong id="ch7age">— мс</strong></div></article>
      <article class="channel-card ch8"><div class="channel-top"><div class="channel-label"><span class="channel-symbol">⌁</span><div><div class="channel-name">CH8</div><div class="channel-function">Предел напряжения DAC гусениц · SBUS</div></div></div><span class="pill" id="ch8state">Ожидание</span></div><div class="pulse-block"><span class="metric-label">SBUS CH8 · эквивалент, мкс</span><strong class="pulse-value" id="ch8pulse">—</strong></div><div class="axis-track linear"><div class="axis-fill" id="ch8bar"></div></div><div class="range-labels"><span>2,5 В</span><span>2,9 В</span><span>3,3 В</span></div><div class="command-line"><span class="metric-label">Максимум DAC гусениц</span><strong class="channel-value" id="ch8value">—</strong></div><div class="channel-age">Возраст сигнала: <strong id="ch8age">— мс</strong></div></article>
    </div>
    <p class="panel-kicker" id="telemetryTime" style="margin:11px 2px 0">Ожидание данных радиоприёмника…</p>
  </section>

  <div class="work-grid" id="calibration">
    <section class="panel calibration-panel" aria-labelledby="calibrationTitle">
      <div class="panel-head"><h2 id="calibrationTitle">Калибровка каналов</h2><span class="panel-kicker">Профиль радиоуправления</span></div>
      <div class="calibration-intro">Калибруются только CH1–CH4. CH7 управляет сервоприводом на GPIO4 без калибровки и отображается для диагностики. CH8 не калибруется и задаёт предел 2,5–3,3 В для встроенных DAC гусениц. Щётка получает цифровой сигнал HIGH/LOW на GPIO18. Полная процедура: 1) «Измерить центр»; 2) «Начать сбор диапазонов»; 3) провести каждый из CH1–CH4 через MIN и MAX; 4) «Завершить проверку»; 5) «Сохранить калибровку». До успешного сохранения полного профиля приводы остаются заблокированными. Перед калибровкой отключите силовое питание двигателей и актуатора.</div>
      <div class="calibration-list">
        <div class="axis-setting"><div class="axis-caption"><div class="channel-name">CH1 · Поворот</div><div class="axis-range" id="axis1range">Диапазон ещё не измерен</div></div><div class="axis-value"><span>MIN</span><strong id="min1">—</strong></div><div class="axis-value"><span>CENTER</span><strong id="center1">—</strong></div><div class="axis-value"><span>MAX</span><strong id="max1">—</strong></div><label class="deadband-field"><span>Deadband</span><input class="axis-input" type="number" id="db1" min="0" max="0.20" step="0.01" value="0.04" aria-label="Deadband CH1"></label><div class="axis-actions"><label class="axis-check"><input type="checkbox" id="inv1">Инверсия</label><button class="axis-apply" id="apply1" onclick="applyAxisSettings(1)">Применить и сохранить</button></div></div>
        <div class="axis-setting"><div class="axis-caption"><div class="channel-name">CH2 · Движение</div><div class="axis-range" id="axis2range">Диапазон ещё не измерен</div></div><div class="axis-value"><span>MIN</span><strong id="min2">—</strong></div><div class="axis-value"><span>CENTER</span><strong id="center2">—</strong></div><div class="axis-value"><span>MAX</span><strong id="max2">—</strong></div><label class="deadband-field"><span>Deadband</span><input class="axis-input" type="number" id="db2" min="0" max="0.20" step="0.01" value="0.04" aria-label="Deadband CH2"></label><div class="axis-actions"><label class="axis-check"><input type="checkbox" id="inv2">Инверсия</label><button class="axis-apply" id="apply2" onclick="applyAxisSettings(2)">Применить и сохранить</button></div></div>
        <div class="axis-setting"><div class="axis-caption"><div class="channel-name">CH3 · Щётка</div><div class="axis-range" id="axis3range">Диапазон ещё не измерен</div></div><div class="axis-value"><span>MIN</span><strong id="min3">—</strong></div><div class="axis-value"><span>CENTER</span><strong id="center3">—</strong></div><div class="axis-value"><span>MAX</span><strong id="max3">—</strong></div><label class="deadband-field"><span>Deadband</span><input class="axis-input" type="number" id="db3" min="0.25" max="0.40" step="0.01" value="0.25" aria-label="Deadband CH3"></label><div class="axis-actions"><label class="axis-check"><input type="checkbox" id="inv3">Инверсия</label><button class="axis-apply" id="apply3" onclick="applyAxisSettings(3)">Применить и сохранить</button></div></div>
        <div class="axis-setting"><div class="axis-caption"><div class="channel-name">CH4 · Актуатор</div><div class="axis-range" id="axis4range">Диапазон ещё не измерен</div></div><div class="axis-value"><span>MIN</span><strong id="min4">—</strong></div><div class="axis-value"><span>CENTER</span><strong id="center4">—</strong></div><div class="axis-value"><span>MAX</span><strong id="max4">—</strong></div><label class="deadband-field"><span>Deadband</span><input class="axis-input" type="number" id="db4" min="0" max="0.20" step="0.01" value="0.04" aria-label="Deadband CH4"></label><div class="axis-actions"><label class="axis-check"><input type="checkbox" id="inv4">Инверсия</label><button class="axis-apply" id="apply4" onclick="applyAxisSettings(4)">Применить и сохранить</button></div></div>
      </div>
    </section>

    <aside class="panel actions-panel" aria-labelledby="actionsTitle">
      <div class="panel-head"><h2 id="actionsTitle">Действия</h2><span class="panel-kicker">Мастер настройки</span></div>
      <div class="button-row">
        <button class="action-button success" id="calCenter" onclick="sendCalibrationCommand('/api/calibration/center')"><span class="action-icon">◎</span><span>Измерить центр</span></button>
        <button class="action-button" id="calRangeStart" onclick="sendCalibrationCommand('/api/calibration/range/start')"><span class="action-icon">↔</span><span>Начать сбор диапазонов</span></button>
        <button class="action-button" id="calRangeStop" onclick="sendCalibrationCommand('/api/calibration/range/stop')"><span class="action-icon">✓</span><span>Завершить проверку</span></button>
        <button class="action-button primary" id="calSave" onclick="sendCalibrationCommand('/api/calibration/save')"><span class="action-icon">▣</span><span>Сохранить калибровку</span></button>
        <button class="action-button danger" id="calReset" onclick="sendCalibrationCommand('/api/calibration/reset', true)"><span class="action-icon">↺</span><span>Сбросить калибровку</span></button>
      </div>
      <div class="cal-message" id="calOperationMessage">Ожидание состояния калибровки…</div>
      <div class="state-mini-grid">
        <div class="state-box"><span class="metric-label">Центр</span><div class="metric-value" id="centersState">Не измерен</div></div>
        <div class="state-box"><span class="metric-label">Диапазоны</span><div class="metric-value" id="rangeState">Не активны</div></div>
        <div class="state-box"><span class="metric-label">Профиль</span><div class="metric-value" id="saveState">Не готов</div></div>
        <div class="state-box"><span class="metric-label">Разрешение</span><div class="metric-value" id="safetyState">DISARM</div></div>
      </div>
    </aside>
  </div>

  <section class="panel" id="diagnostics" aria-labelledby="diagnosticsTitle">
    <div class="panel-head"><h2 id="diagnosticsTitle">Диагностика выходов и оборудования</h2><span class="panel-kicker">Состояние прямых выходов ESP32</span></div>
    <div class="diagnostic-grid">
      <article class="diagnostic-card"><div class="diagnostic-title">SSR1 · GPIO16</div><div class="diagnostic-subtitle">Команда реверса левой гусеницы</div><div class="diagnostic-value" id="ssr1value">—</div><span class="diag-state" id="ssr1state">Нет данных</span></article>
      <article class="diagnostic-card"><div class="diagnostic-title">SSR2 · GPIO17</div><div class="diagnostic-subtitle">Команда реверса правой гусеницы</div><div class="diagnostic-value" id="ssr2value">—</div><span class="diag-state" id="ssr2state">Нет данных</span></article>
      <article class="diagnostic-card"><div class="diagnostic-title">SSR3 · GPIO13</div><div class="diagnostic-subtitle">Команда реверса щётки</div><div class="diagnostic-value" id="ssr3value">—</div><span class="diag-state" id="ssr3state">Нет данных</span></article>
      <article class="diagnostic-card"><div class="diagnostic-title">ESP32 DAC · левая гусеница</div><div class="diagnostic-subtitle">GPIO25 · 0–3,3 В</div><div class="diagnostic-value" id="dacLeftCode">—</div><div class="dac-meter"><span id="dacLeftMeter"></span></div><span class="diag-state" id="dacLeftState">Нет данных</span></article>
      <article class="diagnostic-card"><div class="diagnostic-title">ESP32 DAC · правая гусеница</div><div class="diagnostic-subtitle">GPIO26 · 0–3,3 В</div><div class="diagnostic-value" id="dacRightCode">—</div><div class="dac-meter"><span id="dacRightMeter"></span></div><span class="diag-state" id="dacRightState">Нет данных</span></article>
      <article class="diagnostic-card"><div class="diagnostic-title">Щётка · GPIO18</div><div class="diagnostic-subtitle">Команда выхода и фактическое чтение GPIO</div><div class="diagnostic-value" id="brushOutputValue">—</div><span class="diag-state" id="brushOutputState">Нет данных</span><span class="diag-state" id="brushRfInfo">Ожидание статуса приёмника</span></article>
      <article class="diagnostic-card"><div class="diagnostic-title">Сервопривод · GPIO4</div><div class="diagnostic-subtitle">Фактическая команда PWM и разрешение радиосвязи</div><div class="diagnostic-value" id="servoOutputValue">—</div><span class="diag-state" id="servoOutputState">Нет данных</span></article>
      <article class="diagnostic-card"><div class="diagnostic-title">Разрешение SSR1–SSR3</div><div class="diagnostic-subtitle">Общая программная блокировка</div><div class="diagnostic-value" id="relayPermitValue">—</div><span class="diag-state" id="relayPermitState">Нет данных</span></article>
    </div>
    <div class="safety-diagnostics">
      <h3>Безопасность и причины блокировки</h3>
      <p id="safetySummary">Ожидание телеметрии…</p>
      <ul class="reason-list" id="safetyReasons" hidden></ul>
    </div>
  </section>

  <section class="panel" id="system" aria-labelledby="systemTitle">
    <div class="panel-head"><h2 id="systemTitle">Состояние системы</h2><span class="panel-kicker">ООО БИД · ESP32</span></div>
    <div class="system-grid">
      <div class="system-metric"><div class="metric-label">Wi-Fi сеть</div><div class="metric-value" id="ssid">—</div></div>
      <div class="system-metric"><div class="metric-label">Адрес панели</div><div class="metric-value" id="ip">—</div></div>
      <div class="system-metric"><div class="metric-label">Подключено устройств</div><div class="metric-value" id="clients">—</div></div>
      <div class="system-metric"><div class="metric-label">Свободная память</div><div class="metric-value" id="heap">—</div></div>
    </div>
    <div class="system-footer"><span>Версия интерфейса: <strong id="version">—</strong></span><span>Локальный режим · Интернет не требуется</span></div>
  </section>
  <footer>ООО БИД · Гусеничная платформа · Локальная сервисная веб-панель</footer>
</main>
</div>
<script>
  const el = (id) => document.getElementById(id);
  // Исторический результат от предыдущего открытия страницы не выдаём за новую ошибку.
  let calibrationCommandRequestedInPage = false;
  let telemetryRefreshInFlight = false;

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
    if (document.hidden) return;
    try {
      const response = await fetch("/api/status", { cache: "no-store" });
      if (!response.ok) throw new Error("HTTP " + response.status);
      const data = await response.json();
      if (!data.ok) throw new Error("Контроллер вернул ошибку");

      el("statusDot").className = "status-dot ok";
      el("connectionState").textContent = "Связь с ESP32 установлена";
      el("connectionHint").textContent = "Данные обновляются автоматически";
      el("ssid").textContent = data.ssid;
      el("ip").textContent = data.ip;
      el("uptime").textContent = formatUptime(data.uptime_ms);
      el("clients").textContent = String(data.clients);
      el("heap").textContent = Math.round(data.free_heap / 1024) + " КБ";
      el("version").textContent = data.web_version;
    } catch (error) {
      el("statusDot").className = "status-dot bad";
      el("connectionState").textContent = "Нет связи с контроллером";
      el("connectionHint").textContent = "Проверьте Wi-Fi и обновите страницу";
    }
  }

  async function refreshTelemetry() {
    if (document.hidden || telemetryRefreshInFlight) return;
    telemetryRefreshInFlight = true;
    try {
      const response = await fetch("/api/telemetry", { cache: "no-store" });
      if (!response.ok) throw new Error("HTTP " + response.status);
      const data = await response.json();
      if (!data.ok || !data.available) throw new Error("Телеметрия ещё не опубликована");

      el("calibrationState").textContent = data.calibration_ready ? "ГОТОВА" : "НЕ ВЫПОЛНЕНА";
      el("safetyState").textContent = data.armed ? "ARMED" : "DISARM";
      el("safetyState").style.color = data.armed ? "var(--green)" : "var(--muted)";

      data.channels.forEach((channel) => {
        const prefix = "ch" + channel.id;
        const state = el(prefix + "state");
        if (!state) return;

        // Показываем последнюю измеренную ширину даже у невалидного сигнала:
        // именно 900/1500 мкс CH3 нужны для диагностики аппаратного FailSafe.
        el(prefix + "pulse").textContent = channel.pulse_us > 0
          ? channel.pulse_us + " мкс" : "нет импульсов";
        el(prefix + "age").textContent = channel.age_ms + " мс";

        if (!channel.signal_valid) {
          state.textContent = channel.id === 3 && data.radio_link.ch3_failsafe_900us
            ? "FAILSAFE 900 мкс"
            : (channel.pulse_us > 0 ? "Импульс вне допуска" : "Нет сигнала");
          state.className = "pill bad";
        } else {
          state.textContent = "PWM OK";
          state.className = "pill ok";
        }

        const fill = el(prefix + "bar");
        const valueEl = el(prefix + "value");
        if (!channel.signal_valid || !Number.isFinite(channel.value)) {
          fill.style.width = "0";
          fill.style.left = (channel.id === 7 || channel.id === 8) ? "0%" : "50%";
          valueEl.textContent = "НЕТ СИГНАЛА";
          return;
        }

        const isLinearChannel = channel.id === 7 || channel.id === 8;
        const value = Math.max(isLinearChannel ? 0 : -1, Math.min(1, channel.value));
        if (isLinearChannel) {
          fill.style.left = "0%";
          fill.style.width = (value * 100) + "%";
          const maximumPercent = channel.id === 7 ? 150 : 100;
          valueEl.textContent = channel.id === 8
            ? (2.5 + value * 2.5).toFixed(2) + " В"
            : Math.round(value * maximumPercent) + "%";
        } else {
          fill.style.left = (value < 0 ? 50 + value * 50 : 50) + "%";
          fill.style.width = (Math.abs(value) * 50) + "%";
          valueEl.textContent = (value > 0 ? "+" : "") + value.toFixed(3);
        }
      });

      updateOutputDiagnostics(data);
      updateSafetyDiagnostics(data);

      el("telemetryTime").textContent =
        "Обновление ESP32: " + data.updated_ms + " мс от запуска · обновление панели 1 раз/с";
    } catch (error) {
      el("telemetryTime").textContent = "Нет актуальной телеметрии: " + error.message;
      el("safetySummary").textContent = "Диагностика недоступна: нет связи с ESP32.";
      el("safetySummary").style.color = "var(--red)";
      for (const i of [1, 2, 3, 4, 7, 8]) {
        const state = el("ch" + i + "state");
        if (state) {
          state.textContent = "Нет данных";
          state.className = "pill bad";
        }
      }
    } finally {
      telemetryRefreshInFlight = false;
    }
  }

  function setDiagnosticState(valueId, stateId, active, activeText, inactiveText) {
    el(valueId).textContent = active ? "ВКЛ" : "ВЫКЛ";
    const state = el(stateId);
    state.textContent = active ? activeText : inactiveText;
    state.className = "diag-state " + (active ? "ok" : "");
  }

  function updateDacDiagnostic(name, dac) {
    const code = Number(dac.code) || 0;
    el("dac" + name + "Code").textContent = code + " / 255 · " + (code / 255 * 3.3).toFixed(2) + " В";
    el("dac" + name + "Meter").style.width =
      (Math.max(0, Math.min(255, code)) / 255 * 100) + "%";
    const state = el("dac" + name + "State");
    state.textContent = dac.ready ? "GPIO · ВЫХОД ГОТОВ" : "ВЫХОД НЕ ГОТОВ";
    state.className = "diag-state " + (dac.ready ? "ok" : "bad");
  }

  function updateOutputDiagnostics(data) {
    setDiagnosticState("ssr1value", "ssr1state", data.relays.ssr1,
      "Реверс активен", "Реверс не активен");
    setDiagnosticState("ssr2value", "ssr2state", data.relays.ssr2,
      "Реверс активен", "Реверс не активен");
    setDiagnosticState("ssr3value", "ssr3state", data.relays.ssr3,
      "Реверс активен", "Реверс не активен");

    updateDacDiagnostic("Left", { ready: data.outputs.ready, code: data.outputs.left_code });
    updateDacDiagnostic("Right", { ready: data.outputs.ready, code: data.outputs.right_code });
    setDiagnosticState("brushOutputValue", "brushOutputState", data.outputs.brush_high,
      "Команда GPIO18: HIGH", "Команда GPIO18: LOW");
    const pinReadbackHigh = data.outputs.gpio18_readback_high;
    const outputState = el("brushOutputState");
    outputState.textContent = "Команда " + (data.outputs.brush_high ? "HIGH" : "LOW") +
      " · чтение GPIO18 " + (pinReadbackHigh ? "HIGH" : "LOW");
    outputState.className = "diag-state " +
      (data.outputs.brush_high === pinReadbackHigh ? (pinReadbackHigh ? "ok" : "") : "bad");

    const servo = data.servo_output;
    el("servoOutputValue").textContent =
      servo.pulse_us > 0 ? servo.pulse_us + " мкс" : "Нет выхода";
    const servoState = el("servoOutputState");
    servoState.textContent = servo.radio_permitted
      ? "Радиоканал разрешён"
      : "Удержание последнего положения · RF блокировка";
    servoState.className = "diag-state " + (servo.radio_permitted ? "ok" : "bad");

    const ch3 = data.channels.find(channel => channel.id === 3);
    const radio = data.radio_link;
    const ch3Pulse = ch3 && ch3.pulse_us > 0 ? ch3.pulse_us + " мкс" : "нет импульсов";
    const sbusState = !radio.sbus_fresh ? "SBUS: НЕТ КАДРОВ"
      : radio.sbus_failsafe ? "SBUS: FAILSAFE"
      : radio.sbus_loss_persistent ? "SBUS: ПОТЕРЯ КАДРОВ"
      : radio.sbus_frame_lost ? "SBUS: FRAME LOST"
      : "SBUS: OK";
    const rfText = "CH3 " + ch3Pulse + " · " + sbusState +
      " · допуск щётки " + (radio.brush_permitted ? "ДА" : "НЕТ");
    el("brushRfInfo").textContent = rfText;
    el("brushRfInfo").className = "diag-state " +
      (radio.brush_permitted ? "ok" : "bad");

    el("relayPermitValue").textContent = data.relays.permitted ? "РАЗРЕШЕНО" : "ЗАБЛОКИРОВАНО";
    const permitState = el("relayPermitState");
    permitState.textContent = data.relays.permitted
      ? "Выходы допускаются логикой" : "Команды реле заблокированы";
    permitState.className = "diag-state " + (data.relays.permitted ? "ok" : "bad");
  }

  function updateSafetyDiagnostics(data) {
    const reasons = [];
    const radioStates = [
      "Ожидание корректных входных сигналов",
      "Ожидание нейтрального положения стиков",
      "Подтверждение нейтрали перед повторным запуском",
      "Радиоуправление разрешено",
      "Потерян один или несколько радиоканалов"
    ];

    if (!data.calibration_ready) reasons.push("Не выполнена калибровка CH1–CH4.");
    if (data.calibration_pending_save) reasons.push("Изменения калибровки ещё не сохранены.");

    const lostChannels = data.channels
      .filter(channel => channel.id <= 4)
      .filter(channel => !channel.signal_valid)
      .map(channel => "CH" + channel.id);
    if (lostChannels.length) reasons.push("Нет корректного сигнала: " + lostChannels.join(", ") + ".");

    if (data.radio_state === 1 || data.radio_state === 2) {
      reasons.push("Для повторного разрешения удерживайте CH1–CH4 в нейтрали не менее 250 мс.");
    }
    if (data.radio_state === 4) {
      reasons.push("Обнаружена потеря радиосигнала. После восстановления подтвердите нейтраль.");
    }
    if (!data.outputs.ready) reasons.push("Прямые выходы ESP32 не инициализированы.");
    if (!data.radio_link.sbus_fresh) reasons.push("Нет свежих SBUS-кадров от приёмника.");
    if (data.radio_link.sbus_failsafe) reasons.push("SBUS сообщает FAILSAFE.");
    if (data.radio_link.sbus_loss_persistent) reasons.push("Подтверждена устойчивая потеря SBUS-кадров.");
    if (data.radio_link.ch3_failsafe_900us) reasons.push("На CH3 обнаружен аппаратный FailSafe 900 мкс.");
    if (data.outputs.brush_high !== data.outputs.gpio18_readback_high) {
      reasons.push("Несовпадение команды GPIO18 и чтения уровня самого вывода ESP32.");
    }
    const summary = el("safetySummary");
    const list = el("safetyReasons");
    if (data.armed) {
      summary.textContent = "Общее разрешение управления активно. " + radioStates[data.radio_state];
      summary.style.color = "var(--green)";
    } else if (reasons.length) {
      summary.textContent = "Управление заблокировано. Причин: " + reasons.length + ".";
      summary.style.color = "var(--red)";
    } else {
      summary.textContent = "Общее разрешение не получено. " +
        (radioStates[data.radio_state] || "Проверьте состояние системы.");
      summary.style.color = "var(--orange)";
    }

    list.innerHTML = "";
    reasons.forEach(reason => {
      const item = document.createElement("li");
      item.textContent = reason;
      list.appendChild(item);
    });
    list.hidden = reasons.length === 0;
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
      calibrationCommandRequestedInPage = true;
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
    if (document.hidden) return;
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

      let message;
      let messageClass = "cal-message";
      if (data.busy) {
        message = "Выполняется: " + data.message;
      } else if (calibrationCommandRequestedInPage && data.request_id) {
        message = data.message;
        messageClass += data.last_success ? " ok" : " bad";
      } else if (data.centers_set) {
        message = "Центр CH1–CH4 измерен. CH7 и CH8 только измеряются и не калибруются.";
      } else {
        message = "Ожидание команды. Для начала нажмите «Измерить центр»; калибровать CH7 и CH8 не нужно.";
      }
      el("calOperationMessage").textContent = message;
      el("calOperationMessage").className = messageClass;

      data.axes.forEach((axis) => {
        const id = axis.id;
        el("axis" + id + "range").textContent = data.calibration_ready
          ? "Диапазон измерен"
          : (data.centers_set ? "Центр измерен · нужны крайние положения"
                              : "Диапазон ещё не измерен");
        el("min" + id).textContent = axis.min_us > 0 ? String(axis.min_us) : "—";
        el("center" + id).textContent = axis.center_us > 0 ? String(axis.center_us) : "—";
        el("max" + id).textContent = axis.max_us > 0 ? String(axis.max_us) : "—";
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
  setInterval(refreshStatus, 10000);
  setInterval(refreshTelemetry, 1000);
  setInterval(refreshCalibrationState, 5000);
</script>
</body>
</html>)HTML";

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

    char values[6][16];
    for (uint8_t i = 0; i < 6; ++i) {
        if (snapshot.channels[i].calibratedValid &&
            isfinite(snapshot.channels[i].normalizedValue)) {
            snprintf(values[i], sizeof(values[i]), "%.3f",
                     static_cast<double>(snapshot.channels[i].normalizedValue));
        } else {
            strcpy(values[i], "null");
        }
    }

    char json[2560];
    const int written = snprintf(
        json, sizeof(json),
        "{\"ok\":true,\"available\":%s,\"updated_ms\":%lu,"
        "\"calibration_ready\":%s,\"calibration_pending_save\":%s,"
        "\"all_channels_valid\":%s,\"armed\":%s,"
        "\"channels\":["
        "{\"id\":1,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s},"
        "{\"id\":2,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s},"
        "{\"id\":3,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s},"
        "{\"id\":4,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s},"
        "{\"id\":7,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s},"
        "{\"id\":8,\"pulse_us\":%u,\"age_ms\":%lu,\"signal_valid\":%s,\"calibrated_valid\":%s,\"value\":%s}],"
        "\"speed_limit_percent\":%u,"
        "\"outputs\":{\"ready\":%s,\"left_code\":%u,\"right_code\":%u,\"brush_high\":%s,\"gpio18_readback_high\":%s},"
        "\"servo_output\":{\"pulse_us\":%u,\"radio_permitted\":%s},"
        "\"relays\":{\"ssr1\":%s,\"ssr2\":%s,\"ssr3\":%s,\"permitted\":%s},"
        "\"radio_state\":%u,\"radio_neutral\":%s,"
        "\"radio_link\":{\"sbus_fresh\":%s,\"sbus_failsafe\":%s,\"sbus_frame_lost\":%s,"
        "\"sbus_loss_persistent\":%s,\"ch3_failsafe_900us\":%s,\"brush_permitted\":%s,"
        "\"brush_command_valid\":%s,\"brush_command_speed\":%.3f}}",

        available ? "true" : "false",
        static_cast<unsigned long>(snapshot.updatedAtMs),
        snapshot.calibrationReady ? "true" : "false",
        snapshot.calibrationPendingSave ? "true" : "false",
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
        snapshot.channels[3].calibratedValid ? "true" : "false", values[3],

        snapshot.channels[4].pulseUs, static_cast<unsigned long>(snapshot.channels[4].ageMs),
        snapshot.channels[4].signalValid ? "true" : "false",
        snapshot.channels[4].calibratedValid ? "true" : "false", values[4],

        snapshot.channels[5].pulseUs, static_cast<unsigned long>(snapshot.channels[5].ageMs),
        snapshot.channels[5].signalValid ? "true" : "false",
        snapshot.channels[5].calibratedValid ? "true" : "false", values[5],

        snapshot.speedLimitPercent,
        snapshot.outputsReady ? "true" : "false",
        static_cast<unsigned int>(snapshot.leftDacCode),
        static_cast<unsigned int>(snapshot.rightDacCode),
        snapshot.brushOutputActive ? "true" : "false",
        snapshot.gpio18ReadbackHigh ? "true" : "false",
        static_cast<unsigned int>(snapshot.servoOutputPulseUs),
        snapshot.servoRadioPermitted ? "true" : "false",
        snapshot.relaySsr1 ? "true" : "false",
        snapshot.relaySsr2 ? "true" : "false",
        snapshot.relaySsr3 ? "true" : "false",
        snapshot.relayOutputsPermitted ? "true" : "false",
        static_cast<unsigned int>(snapshot.radioSafetyState),
        snapshot.radioNeutral ? "true" : "false",
        snapshot.sbusFrameFresh ? "true" : "false",
        snapshot.sbusFailsafe ? "true" : "false",
        snapshot.sbusFrameLost ? "true" : "false",
        snapshot.sbusPersistentFrameLoss ? "true" : "false",
        snapshot.ch3ReceiverFailsafe ? "true" : "false",
        snapshot.brushRadioPermitted ? "true" : "false",
        snapshot.brushCommandValid ? "true" : "false",
        static_cast<double>(snapshot.brushCommandSpeed));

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
    char message[192] = {0};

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

bool webServerHasClients() {
    return httpServer != nullptr && WiFi.softAPgetStationNum() > 0;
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
            terminal.printf("Предупреждение: ошибка остановки HTTP-сервера: %s\n",
                          esp_err_to_name(stopResult));
        }
    }

    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    terminal.println("Сервисный Wi-Fi отключён.");
}

bool webServerBegin() {
    if (httpServer != nullptr) {
        terminal.println("Веб-сервер уже запущен.");
        return true;
    }

    if (calibrationCommandQueue == nullptr) {
        calibrationCommandQueue = xQueueCreate(1, sizeof(WebCalibrationCommand));
        if (calibrationCommandQueue == nullptr) {
            terminal.println("ОШИБКА: не удалось создать очередь калибровочных команд.");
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
        terminal.println("ОШИБКА: не удалось настроить IP точки доступа Wi-Fi.");
        WiFi.mode(WIFI_OFF);
        return false;
    }

    // Открытая точка доступа без WPA-пароля. Доступность сети
    // по-прежнему ограничена сервисной перемычкой GPIO14-GND.
    if (!WiFi.softAP(Config::WEB_AP_SSID,
                     nullptr,
                     Config::WEB_AP_CHANNEL,
                     false,
                     Config::WEB_AP_MAX_CLIENTS)) {
        terminal.println("ОШИБКА: ESP32 не смогла запустить точку доступа Wi-Fi.");
        WiFi.mode(WIFI_OFF);
        return false;
    }

    httpd_config_t serverConfig = HTTPD_DEFAULT_CONFIG();
    serverConfig.server_port = Config::WEB_HTTP_PORT;
    serverConfig.stack_size = 6144;
    // Не позволять обслуживанию HTTP с высоким приоритетом вытеснять
    // основной цикл радио/приводов. Выносим HTTP-сервер на ядро 0 и оставляем приоритет 1, чтобы не конкурировать с основным loop на ядре 1.
    serverConfig.task_priority = 1;
    serverConfig.core_id = 0;
    serverConfig.max_open_sockets = 4;
    serverConfig.max_uri_handlers = 16;
    serverConfig.lru_purge_enable = true;
    serverConfig.recv_wait_timeout = 2;
    serverConfig.send_wait_timeout = 2;

    const esp_err_t startResult = httpd_start(&httpServer, &serverConfig);
    if (startResult != ESP_OK) {
        httpServer = nullptr;
        terminal.printf("ОШИБКА запуска HTTP-сервера: %s\n", esp_err_to_name(startResult));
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
        terminal.printf("ОШИБКА регистрации веб-маршрута: %s\n", esp_err_to_name(registerResult));
        httpd_stop(httpServer);
        httpServer = nullptr;
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
        return false;
    }

    const IPAddress actualIp = WiFi.softAPIP();
    terminal.println();
    terminal.println("Локальная веб-панель запущена.");
    terminal.printf("Wi-Fi SSID: %s\n", Config::WEB_AP_SSID);
    terminal.println("Wi-Fi: открытая сеть, пароль не требуется.");
    terminal.printf("Адрес панели: http://%u.%u.%u.%u/\n",
                  static_cast<unsigned int>(actualIp[0]),
                  static_cast<unsigned int>(actualIp[1]),
                  static_cast<unsigned int>(actualIp[2]),
                  static_cast<unsigned int>(actualIp[3]));
    terminal.println("Веб-панель: телеметрия CH1-CH4, мастер калибровки и настройки каналов.");
    terminal.println();

    return true;
}

