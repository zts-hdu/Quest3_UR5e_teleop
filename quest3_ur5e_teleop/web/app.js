"use strict";

const $ = (id) => document.getElementById(id);
const ui = {
  wsUrl: $("wsUrl"),
  connect: $("connectButton"),
  enterXr: $("enterXrButton"),
  arm: $("armButton"),
  estop: $("estopButton"),
  resetEstop: $("resetEstopButton"),
  calibrateBase: $("calibrateBaseButton"),
  gain: $("gainSlider"),
  gainValue: $("gainValue"),
  hand: $("handSelect"),
  badge: $("connectionBadge"),
  secure: $("secureState"),
  xr: $("xrState"),
  tracking: $("trackingState"),
  trigger: $("triggerState"),
  gripper: $("gripperState"),
  baseYaw: $("baseYawState"),
  telemetry: $("telemetry"),
  message: $("message"),
  canvas: $("xrCanvas"),
  cameraPreview: $("cameraPreview"),
  cameraState: $("cameraState"),
  lerobotState: $("lerobotState"),
  promptInput: $("promptInput"),
  datasetRoot: $("datasetRoot"),
  repoId: $("repoId"),
  readyActionUrl: $("readyActionUrl"),
  createDataset: $("createDatasetButton"),
  loadDataset: $("loadDatasetButton"),
  readyPose: $("readyPoseButton"),
  startCapture: $("startCaptureButton"),
  saveEpisode: $("saveEpisodeButton"),
  discardEpisode: $("discardEpisodeButton"),
  nextEpisode: $("nextEpisodeButton"),
  markSuccess: $("markSuccessButton"),
  markFail: $("markFailButton"),
  stopCapture: $("stopCaptureButton"),
  exportDataset: $("exportDatasetButton"),
  datasetTelemetry: $("datasetTelemetry"),
  eventLog: $("eventLog"),
  captureHud: $("captureHud"),
  hudCaptureState: $("hudCaptureState"),
  hudFrameState: $("hudFrameState"),
  hudCameraPreview: $("hudCameraPreview"),
  hudReady: $("hudReadyButton"),
  hudArm: $("hudArmButton"),
  hudCalibrate: $("hudCalibrateButton"),
  hudStart: $("hudStartButton"),
  hudSave: $("hudSaveButton"),
  hudDiscard: $("hudDiscardButton"),
  hudNext: $("hudNextButton"),
  hudStop: $("hudStopButton"),
  hudEstop: $("hudEstopButton"),
  hudResetEstop: $("hudResetEstopButton"),
  hudExit: $("hudExitButton"),
  hudHint: $("hudHint"),
};

let socket = null;
let xrSession = null;
let referenceSpace = null;
let gl = null;
let sequence = 0;
let armed = false;
let estop = false;
let lastTelemetryAt = 0;
let jogTimer = null;
let latestCalibrationPose = null;
let baseCalibrationPoints = [];
let selectPressedByHand = new Map();
let squeezePressedByHand = new Map();
let lastVrButtonsByHand = new Map();
let cameraImage = new Image();
let cameraImageLoaded = false;
let cameraLoadPending = false;
let cameraTexture = null;
let cameraProgram = null;
let cameraBuffer = null;
let cameraTextureDirty = false;
let lastCameraRequestAt = 0;
let lastCameraPreviewAt = 0;
let preferredXrMode = "immersive-vr";
let activeXrMode = "";
let latestLerobotStatus = null;
let lastReadyAt = 0;

const defaultScheme = location.protocol === "https:" ? "wss:" : "ws:";
ui.wsUrl.value = `${defaultScheme}//${location.host}/ws`;
ui.secure.textContent = window.isSecureContext ? "安全" : "不安全";

function setMessage(text, isError = false) {
  ui.message.textContent = text;
  ui.message.style.color = isError ? "#ff9b9b" : "";
  appendLog(text, isError ? "ERR" : "INFO");
}

function appendLog(text, level = "INFO") {
  const stamp = new Date().toLocaleTimeString("zh-CN", { hour12: false });
  const line = `[${stamp}] ${level} ${text}`;
  const previous = ui.eventLog.textContent === "log ready"
    ? ""
    : ui.eventLog.textContent;
  ui.eventLog.textContent = `${line}\n${previous}`.split("\n").slice(0, 80).join("\n");
}

function connected() {
  return socket && socket.readyState === WebSocket.OPEN;
}

function send(packet) {
  if (!connected()) return false;
  socket.send(JSON.stringify({ version: 2, seq: sequence++, ...packet }));
  return true;
}

function connect() {
  if (socket) socket.close();
  try {
    socket = new WebSocket(ui.wsUrl.value.trim());
  } catch (error) {
    setMessage(`WebSocket 地址无效：${error.message}`, true);
    return;
  }
  ui.badge.textContent = "连接中";
  socket.addEventListener("open", () => {
    ui.badge.textContent = "已连接";
    ui.badge.classList.add("online");
    ui.arm.disabled = false;
    setMessage("Bridge 已连接。进入 VR 后先使能；下方 Grip/Squeeze 运动，上方 Trigger 控制夹爪。");
  });
  socket.addEventListener("close", () => {
    armed = false;
    updateArmButton();
    ui.badge.textContent = "未连接";
    ui.badge.classList.remove("online");
    ui.arm.disabled = true;
    setMessage("Bridge 已断开，PC watchdog 已触发停止。", true);
  });
  socket.addEventListener("error", () => {
    setMessage("WebSocket 连接失败。请检查证书、地址和防火墙。", true);
  });
  socket.addEventListener("message", (event) => {
    let reply;
    try { reply = JSON.parse(event.data); } catch (_) { return; }
    if (reply.type === "error") {
      setMessage(`${reply.code}: ${reply.message}`, true);
      if (reply.code === "invalid_packet" && baseCalibrationPoints.length >= 3) {
        baseCalibrationPoints = [];
        ui.baseYaw.textContent = "0/3";
      }
    } else if (reply.type === "ack") {
      estop = Boolean(reply.estop);
      if (reply.reason === "estop") armed = false;
      if (typeof reply.gripper_position === "number") {
        const percent = Math.round((reply.gripper_position / 255) * 100);
        ui.gripper.textContent = `${percent}%`;
      } else if (typeof reply.gripper_closed === "boolean") {
        ui.gripper.textContent = reply.gripper_closed ? "合" : "开";
      }
      if (typeof reply.base_yaw_offset === "number") {
        const degrees = reply.base_yaw_offset * 180 / Math.PI;
        if (reply.base_calibration === "three_point") {
          ui.baseYaw.textContent = "三点";
        } else {
          ui.baseYaw.textContent = `${degrees.toFixed(1)}°`;
        }
      }
      if (reply.reason === "base_calibrated") {
        setMessage("基座方向已标定：当前手柄朝向被设为 UR base_link +X。");
      }
      if (reply.reason === "base_points_calibrated") {
        baseCalibrationPoints = [];
        ui.baseYaw.textContent = "三点";
        setMessage("三点基座标定完成：已建立 Quest 空间到 UR base_link 的坐标映射。");
      }
      updateArmButton();
    }
  });
}

function updateArmButton() {
  ui.arm.textContent = armed ? "已使能" : "使能";
  ui.arm.classList.toggle("armed", armed);
  ui.hudArm.textContent = armed ? "失能" : "使能";
  ui.hudArm.classList.toggle("armed", armed);
}

function setArmed(nextArmed, reason = "") {
  if (estop && nextArmed) {
    armed = false;
    updateArmButton();
    if (reason) setMessage("软件急停未复位，不能使能。", true);
    return false;
  }
  armed = Boolean(nextArmed);
  updateArmButton();
  if (!armed) stopMotion();
  if (reason) {
    setMessage(`${reason}：${armed ? "已使能" : "已取消使能"}`);
  }
  return true;
}

function stopMotion() {
  send({
    type: "twist",
    enable: false,
    gain: Number(ui.gain.value) / 100,
    linear: { x: 0, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: 0 },
  });
}

ui.connect.addEventListener("click", connect);
ui.arm.addEventListener("click", () => {
  if (estop) {
    setMessage("请先复位软件急停。", true);
    return;
  }
  setArmed(!armed);
});
function latchEstop(source = "UI") {
  armed = false;
  estop = true;
  updateArmButton();
  send({ type: "estop" });
  setMessage(`${source}：软件急停已锁存，输出为零。`, true);
}

function resetEstop(source = "UI") {
  armed = false;
  estop = false;
  updateArmButton();
  if (send({ type: "reset_estop" })) {
    setMessage(`${source}：软件急停已复位；需重新点击使能。`);
  }
}

ui.estop.addEventListener("click", () => latchEstop("主页"));
ui.resetEstop.addEventListener("click", () => resetEstop("主页"));
function latestPoint() {
  if (!latestCalibrationPose) return null;
  const p = latestCalibrationPose.pose.position;
  return { x: p.x, y: p.y, z: p.z };
}

function requestYawCalibration(sourceLabel) {
  if (!latestCalibrationPose) {
    setMessage("进入 VR 并保持手柄跟踪后再标定方向。", true);
    return false;
  }
  if (armed) {
    setMessage("标定方向前请先取消使能，避免运动中改变坐标映射。", true);
    return false;
  }
  const sent = send({
    type: "calibrate_base",
    timestamp_ms: latestCalibrationPose.timestamp_ms,
    handedness: latestCalibrationPose.handedness,
    gain: Number(ui.gain.value) / 100,
    pose: latestCalibrationPose.pose,
  });
  if (sent) {
    setMessage(`${sourceLabel}：已发送基座方向标定请求。`);
  }
  return sent;
}

function captureBaseCalibrationPoint(sourceLabel) {
  if (!latestCalibrationPose) {
    setMessage("进入 VR 并保持手柄跟踪后再采集标定点。", true);
    return false;
  }
  if (armed) {
    setMessage("采集标定点前请先取消使能，避免运动中改变坐标映射。", true);
    return false;
  }
  const labels = ["base 原点", "base +X 点", "base +Y 点"];
  const point = latestPoint();
  baseCalibrationPoints.push(point);
  if (baseCalibrationPoints.length < 3) {
    ui.baseYaw.textContent = `${baseCalibrationPoints.length}/3`;
    setMessage(
      `${sourceLabel}：已采集 ${labels[baseCalibrationPoints.length - 1]}；` +
      `下一点请采集 ${labels[baseCalibrationPoints.length]}。`
    );
    return true;
  }
  const sent = send({
    type: "calibrate_base_points",
    timestamp_ms: latestCalibrationPose.timestamp_ms,
    handedness: latestCalibrationPose.handedness,
    gain: Number(ui.gain.value) / 100,
    points: {
      origin: baseCalibrationPoints[0],
      x: baseCalibrationPoints[1],
      y: baseCalibrationPoints[2],
    },
  });
  if (sent) {
    ui.baseYaw.textContent = "发送中";
    setMessage(`${sourceLabel}：三点已采集，正在发送基座标定。`);
  } else {
    baseCalibrationPoints = [];
    ui.baseYaw.textContent = "0/3";
  }
  return sent;
}

ui.calibrateBase.addEventListener("click", () => {
  captureBaseCalibrationPoint("网页按钮");
});
ui.gain.addEventListener("input", () => {
  ui.gainValue.textContent = `${ui.gain.value}%`;
});

function lerobotPayload() {
  return {
    prompt: ui.promptInput.value.trim(),
    root: ui.datasetRoot.value.trim(),
    repo_id: ui.repoId.value.trim(),
  };
}

function renderLerobotStatus(status) {
  if (!status) return;
  latestLerobotStatus = status;
  const backend = status.backend || "unknown";
  ui.lerobotState.textContent = status.recording ? "采集中" : backend;
  ui.cameraState.textContent = status.camera_available
    ? `相机 ${status.camera_source || "online"}`
    : `相机等待 ${status.camera_error || ""}`.trim();
  if (status.root) ui.datasetRoot.value = status.root;
  if (status.repo_id) ui.repoId.value = status.repo_id;
  if (status.prompt && !ui.promptInput.matches(":focus")) {
    ui.promptInput.value = status.prompt;
  }
  ui.datasetTelemetry.textContent =
    `backend: ${backend}\n` +
    `repo: ${status.repo_id || "-"}\n` +
    `root: ${status.root || "-"}\n` +
    `path: ${status.dataset_path || "-"}\n` +
    `recording: ${Boolean(status.recording)}  frames: ${status.episode_frames || 0}\n` +
    `episodes: ${status.saved_episodes || 0}  outcome: ${status.episode_outcome || "unmarked"}\n` +
    `camera: ${status.camera_available ? "online" : "waiting"} ${status.camera_source || ""}\n` +
    `export: ${status.export_path || "-"}\n` +
    `last_error: ${status.last_error || status.error || "-"}`;
  ui.hudCaptureState.textContent = status.recording
    ? "采集中"
    : `已保存 ${status.saved_episodes || 0}`;
  ui.hudFrameState.textContent =
    `${status.episode_frames || 0} frames · ${status.episode_outcome || "unmarked"}`;
  ui.hudHint.textContent = status.recording
    ? "Grip 遥操 · Trigger 夹爪 · 保存/丢弃后再下一条"
    : "A Ready · B 开始 · 标定可选 · Grip/Trigger 正常";
}

async function lerobotRequest(action, payload = lerobotPayload()) {
  try {
    const response = await fetch(`/api/lerobot/${action}`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
    const data = await response.json();
    renderLerobotStatus(data);
    if (!response.ok || data.ok === false) {
      setMessage(`LeRobot ${action}: ${data.error || data.last_error || "失败"}`, true);
      return null;
    }
    const datasetPath = data.dataset_path || "";
    const pathText = data.export_path
      ? ` export=${data.export_path}`
      : datasetPath && ["create", "load", "export"].includes(action)
        ? ` path=${datasetPath}`
        : "";
    setMessage(`LeRobot ${action}: OK${pathText}`);
    return data;
  } catch (error) {
    setMessage(`LeRobot ${action}: ${error.message}`, true);
    return null;
  }
}

async function refreshLerobotStatus() {
  try {
    const response = await fetch("/api/lerobot/status", { cache: "no-store" });
    const data = await response.json();
    renderLerobotStatus(data);
  } catch (_) {
    ui.lerobotState.textContent = "离线";
  }
}

async function startCapture(source = "UI") {
  const data = await lerobotRequest("start");
  if (data) appendLog(`${source}: start episode`, "CAP");
  return data;
}

async function saveEpisode(source = "UI") {
  const data = await lerobotRequest("save", {});
  if (data && data.last_error) {
    setMessage(`${source}: save failed: ${data.last_error}`, true);
    return null;
  }
  if (data) appendLog(`${source}: save episode`, "CAP");
  return data;
}

async function discardEpisode(source = "UI") {
  const data = await lerobotRequest("discard", {});
  if (data) appendLog(`${source}: discard episode`, "CAP");
  return data;
}

async function saveAndNextEpisode(source = "UI") {
  const saved = await saveEpisode(source);
  if (!saved) return null;
  return startCapture(`${source}: next`);
}

async function stopCapture(source = "UI") {
  const data = await lerobotRequest("stop", {});
  if (data) appendLog(`${source}: stop capture`, "CAP");
  return data;
}

async function triggerReady(source = "UI") {
  const url = ui.readyActionUrl.value.trim();
  if (!url) {
    setMessage(`${source}: Ready 动作 URL 未配置；未发送机械臂运动命令。`, true);
    return null;
  }
  if (performance.now() - lastReadyAt < 800) return null;
  lastReadyAt = performance.now();
  try {
    const response = await fetch("/api/ready", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ url }),
    });
    const data = await response.json();
    if (!response.ok || data.ok === false) {
      setMessage(
        `${source}: Ready 失败 ${data.status || response.status} ${data.error || data.body || ""}`,
        true
      );
      return null;
    }
    setMessage(`${source}: Ready OK ${data.url}`);
    return data;
  } catch (error) {
    setMessage(`${source}: Ready 请求失败：${error.message}`, true);
    return null;
  }
}

ui.createDataset.addEventListener("click", () => lerobotRequest("create"));
ui.loadDataset.addEventListener("click", () => lerobotRequest("load"));
ui.readyPose.addEventListener("click", () => triggerReady("主页"));
ui.startCapture.addEventListener("click", () => startCapture("主页"));
ui.saveEpisode.addEventListener("click", () => saveEpisode("主页"));
ui.discardEpisode.addEventListener("click", () => discardEpisode("主页"));
ui.nextEpisode.addEventListener("click", () => saveAndNextEpisode("主页"));
ui.markSuccess.addEventListener("click", () => (
  lerobotRequest("mark", { outcome: "success" })
));
ui.markFail.addEventListener("click", () => (
  lerobotRequest("mark", { outcome: "fail" })
));
ui.stopCapture.addEventListener("click", () => stopCapture("主页"));
ui.exportDataset.addEventListener("click", () => lerobotRequest("export", {}));
ui.hudReady.addEventListener("click", () => triggerReady("HUD"));
ui.hudArm.addEventListener("click", () => setArmed(!armed, "HUD"));
ui.hudCalibrate.addEventListener("click", () => captureBaseCalibrationPoint("HUD 标定"));
ui.hudStart.addEventListener("click", () => startCapture("HUD"));
ui.hudSave.addEventListener("click", () => saveEpisode("HUD"));
ui.hudDiscard.addEventListener("click", () => discardEpisode("HUD"));
ui.hudNext.addEventListener("click", () => saveAndNextEpisode("HUD"));
ui.hudStop.addEventListener("click", () => stopCapture("HUD"));
ui.hudEstop.addEventListener("click", () => latchEstop("HUD"));
ui.hudResetEstop.addEventListener("click", () => resetEstop("HUD"));
ui.hudExit.addEventListener("click", () => {
  if (xrSession) xrSession.end();
});

function jog(axis, sign) {
  if (!armed || estop) {
    setMessage("点动前请连接、复位急停并使能。", true);
    return false;
  }
  const linear = { x: 0, y: 0, z: 0 };
  linear[axis] = 0.08 * Number(sign);
  send({
    type: "twist",
    enable: true,
    gain: Number(ui.gain.value) / 100,
    linear,
    angular: { x: 0, y: 0, z: 0 },
  });
  return true;
}

function stopJog() {
  if (jogTimer !== null) {
    clearInterval(jogTimer);
    jogTimer = null;
  }
  stopMotion();
}

document.querySelectorAll(".jog").forEach((button) => {
  button.addEventListener("pointerdown", (event) => {
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    if (jog(button.dataset.axis, button.dataset.sign)) {
      jogTimer = setInterval(
        () => jog(button.dataset.axis, button.dataset.sign), 50
      );
    }
  });
  button.addEventListener("pointerup", stopJog);
  button.addEventListener("pointercancel", stopJog);
  button.addEventListener("lostpointercapture", stopJog);
});

async function detectXr() {
  if (!navigator.xr) {
    ui.xr.textContent = "不支持";
    ui.enterXr.disabled = true;
    setMessage("当前浏览器没有 WebXR。请使用 Quest Browser 并通过 HTTPS 打开。", true);
    return;
  }
  const arSupported = await navigator.xr.isSessionSupported("immersive-ar");
  const vrSupported = await navigator.xr.isSessionSupported("immersive-vr");
  preferredXrMode = arSupported ? "immersive-ar" : "immersive-vr";
  ui.xr.textContent = arSupported
    ? "AR透视"
    : vrSupported
      ? "VR相机"
      : "不可用";
  ui.enterXr.disabled = !(arSupported || vrSupported);
}

async function enterXr() {
  if (xrSession) {
    await xrSession.end();
    return;
  }
  try {
    activeXrMode = preferredXrMode;
    xrSession = await navigator.xr.requestSession(activeXrMode, {
      optionalFeatures: ["local-floor", "bounded-floor", "dom-overlay"],
      domOverlay: { root: document.body },
    });
    gl = ui.canvas.getContext("webgl", {
      alpha: activeXrMode === "immersive-ar",
      antialias: false,
      preserveDrawingBuffer: false,
    });
    await gl.makeXRCompatible();
    xrSession.updateRenderState({
      baseLayer: new XRWebGLLayer(xrSession, gl, {
        alpha: activeXrMode === "immersive-ar",
        antialias: false,
        framebufferScaleFactor: 1.0,
      }),
    });
    try {
      referenceSpace = await xrSession.requestReferenceSpace("local-floor");
    } catch (_) {
      referenceSpace = await xrSession.requestReferenceSpace("local");
    }
    xrSession.addEventListener("selectstart", onSelectStart);
    xrSession.addEventListener("selectend", onSelectEnd);
    xrSession.addEventListener("squeezestart", onSqueezeStart);
    xrSession.addEventListener("squeezeend", onSqueezeEnd);
    xrSession.addEventListener("end", () => {
      xrSession = null;
      referenceSpace = null;
      armed = false;
      selectPressedByHand.clear();
      squeezePressedByHand.clear();
      lastVrButtonsByHand.clear();
      latestCalibrationPose = null;
      baseCalibrationPoints = [];
      activeXrMode = "";
      document.body.classList.remove("xr-active");
      ui.baseYaw.textContent = "0/3";
      updateArmButton();
      stopMotion();
      ui.enterXr.textContent = "进入采集";
      ui.tracking.textContent = "未跟踪";
      ui.trigger.textContent = "0.00";
    });
    document.body.classList.add("xr-active");
    ui.enterXr.textContent = "退出采集";
    const overlayType = xrSession.domOverlayState
      ? xrSession.domOverlayState.type
      : "不可用";
    setMessage(
      `已进入采集。mode=${activeXrMode} DOM overlay=${overlayType}；Grip 遥操，Trigger 夹爪。`
    );
    xrSession.requestAnimationFrame(onXrFrame);
  } catch (error) {
    xrSession = null;
    setMessage(`无法进入 VR：${error.message}`, true);
  }
}

function buttonValue(gamepad, index) {
  const button = gamepad && gamepad.buttons[index];
  if (!button) return 0;
  const value = Number(button.value);
  return Math.max(
    Number.isFinite(value) ? value : 0,
    button.pressed ? 1 : 0
  );
}

function buttonPressed(gamepad, index) {
  const button = gamepad && gamepad.buttons[index];
  return Boolean(button && button.pressed);
}

function thumbstick(gamepad) {
  if (!gamepad) return { x: 0, y: 0, pressed: false };
  const axes = gamepad.axes;
  const offset = axes.length >= 4 ? 2 : 0;
  return {
    x: Number(axes[offset] || 0),
    y: Number(axes[offset + 1] || 0),
    pressed: buttonPressed(gamepad, 3),
  };
}

function handKey(inputSource) {
  return inputSource && inputSource.handedness
    ? inputSource.handedness
    : "unknown";
}

function onSelectStart(event) {
  selectPressedByHand.set(handKey(event.inputSource), true);
}

function onSelectEnd(event) {
  selectPressedByHand.set(handKey(event.inputSource), false);
}

function onSqueezeStart(event) {
  squeezePressedByHand.set(handKey(event.inputSource), true);
}

function onSqueezeEnd(event) {
  squeezePressedByHand.set(handKey(event.inputSource), false);
}

cameraImage.addEventListener("load", () => {
  cameraImageLoaded = true;
  cameraTextureDirty = true;
  cameraLoadPending = false;
});

cameraImage.addEventListener("error", () => {
  cameraLoadPending = false;
});

function requestCameraFrame(now) {
  if (cameraLoadPending || now - lastCameraRequestAt < 90) return;
  lastCameraRequestAt = now;
  cameraLoadPending = true;
  cameraImage.src = `/camera.jpg?t=${Date.now()}`;
}

function refreshCameraPreview(now) {
  if (now - lastCameraPreviewAt < 260) return;
  lastCameraPreviewAt = now;
  const src = `/camera.jpg?t=${Date.now()}`;
  ui.cameraPreview.src = src;
  ui.hudCameraPreview.src = src;
}

function compileShader(type, source) {
  const shader = gl.createShader(type);
  gl.shaderSource(shader, source);
  gl.compileShader(shader);
  if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
    throw new Error(gl.getShaderInfoLog(shader));
  }
  return shader;
}

function ensureCameraRenderer() {
  if (cameraProgram || !gl) return;
  const vertex = compileShader(gl.VERTEX_SHADER, `
    attribute vec2 aPosition;
    varying vec2 vUv;
    void main() {
      vUv = vec2((aPosition.x + 1.0) * 0.5, 1.0 - (aPosition.y + 1.0) * 0.5);
      gl_Position = vec4(aPosition, 0.0, 1.0);
    }
  `);
  const fragment = compileShader(gl.FRAGMENT_SHADER, `
    precision mediump float;
    uniform sampler2D uCamera;
    varying vec2 vUv;
    void main() {
      gl_FragColor = texture2D(uCamera, vUv);
    }
  `);
  cameraProgram = gl.createProgram();
  gl.attachShader(cameraProgram, vertex);
  gl.attachShader(cameraProgram, fragment);
  gl.linkProgram(cameraProgram);
  if (!gl.getProgramParameter(cameraProgram, gl.LINK_STATUS)) {
    throw new Error(gl.getProgramInfoLog(cameraProgram));
  }
  cameraBuffer = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, cameraBuffer);
  gl.bufferData(
    gl.ARRAY_BUFFER,
    new Float32Array([-1, -1, 1, -1, -1, 1, 1, 1]),
    gl.STATIC_DRAW
  );
  cameraTexture = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, cameraTexture);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
}

function uploadCameraTexture() {
  if (!cameraImageLoaded || !cameraTextureDirty || !gl || !cameraTexture) return;
  gl.bindTexture(gl.TEXTURE_2D, cameraTexture);
  gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, cameraImage);
  cameraTextureDirty = false;
}

function drawCameraBackground(viewport) {
  ensureCameraRenderer();
  uploadCameraTexture();
  gl.viewport(viewport.x, viewport.y, viewport.width, viewport.height);
  gl.scissor(viewport.x, viewport.y, viewport.width, viewport.height);
  gl.enable(gl.SCISSOR_TEST);
  if (!cameraImageLoaded || !cameraTexture) {
    gl.clearColor(0.02, 0.025, 0.028, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    return;
  }
  gl.clearColor(0, 0, 0, 1);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.useProgram(cameraProgram);
  const location = gl.getAttribLocation(cameraProgram, "aPosition");
  gl.bindBuffer(gl.ARRAY_BUFFER, cameraBuffer);
  gl.enableVertexAttribArray(location);
  gl.vertexAttribPointer(location, 2, gl.FLOAT, false, 0, 0);
  gl.activeTexture(gl.TEXTURE0);
  gl.bindTexture(gl.TEXTURE_2D, cameraTexture);
  gl.uniform1i(gl.getUniformLocation(cameraProgram, "uCamera"), 0);
  gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
}

function drawXrStatus(session, frame, deadman, hasPose) {
  const layer = session.renderState.baseLayer;
  const pose = frame.getViewerPose(referenceSpace);
  gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
  requestCameraFrame(performance.now());

  const bg = estop
    ? [0.42, 0.03, 0.05, 1]
    : deadman > 0.5
      ? [0.03, 0.23, 0.10, 1]
      : armed
        ? [0.03, 0.14, 0.18, 1]
        : [0.025, 0.075, 0.095, 1];

  if (pose) {
    for (const view of pose.views) {
      const viewport = layer.getViewport(view);
      if (activeXrMode === "immersive-ar") {
        gl.viewport(viewport.x, viewport.y, viewport.width, viewport.height);
        gl.scissor(viewport.x, viewport.y, viewport.width, viewport.height);
        gl.enable(gl.SCISSOR_TEST);
        gl.clearColor(0, 0, 0, 0);
        gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      } else {
        drawCameraBackground(viewport);
      }

      // 一个无需 shader 的简易状态条：蓝=已使能，绿=deadman 按下，红=急停/丢跟踪。
      const barWidth = Math.max(8, Math.floor(viewport.width * 0.38));
      const barHeight = Math.max(8, Math.floor(viewport.height * 0.018));
      const x = viewport.x + Math.floor((viewport.width - barWidth) / 2);
      const y = viewport.y + Math.floor(viewport.height * 0.12);
      gl.scissor(x, y, barWidth, barHeight);
      if (estop || !hasPose) {
        gl.clearColor(0.95, 0.10, 0.12, 1);
      } else if (deadman > 0.5) {
        gl.clearColor(0.18, 0.92, 0.45, 1);
      } else if (armed) {
        gl.clearColor(0.16, 0.72, 0.95, 1);
      } else {
        gl.clearColor(0.55, 0.65, 0.68, 1);
      }
      gl.clear(gl.COLOR_BUFFER_BIT);
    }
    gl.disable(gl.SCISSOR_TEST);
  } else {
    gl.viewport(0, 0, layer.framebufferWidth, layer.framebufferHeight);
    if (activeXrMode === "immersive-ar") {
      gl.clearColor(0, 0, 0, 0);
    } else {
      gl.clearColor(bg[0] * 0.5, bg[1] * 0.5, bg[2] * 0.5, bg[3]);
    }
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  }
}

function rawButtonsText(gamepad) {
  if (!gamepad) return "none";
  return Array.from(gamepad.buttons, (b, i) => {
    const value = Math.max(Number(b.value) || 0, b.pressed ? 1 : 0);
    return `${i}:${value.toFixed(2)}${b.pressed ? "P" : ""}`;
  }).join(" ");
}

function handleVrButtons(source, gamepad) {
  const key = handKey(source);
  const current = {
    primary: buttonPressed(gamepad, 4),
    secondary: buttonPressed(gamepad, 5),
    thumbstick: buttonPressed(gamepad, 3),
  };
  const previous = lastVrButtonsByHand.get(key) || {
    primary: false,
    secondary: false,
    thumbstick: false,
  };
  const primaryDown = current.primary && !previous.primary;
  const secondaryDown = current.secondary && !previous.secondary;
  const thumbstickDown = current.thumbstick && !previous.thumbstick;
  lastVrButtonsByHand.set(key, current);

  // Quest Touch 常见映射：A/X=primary, B/Y=secondary, 摇杆按下=thumbstick。
  // 采集模式优先减少认知负担：A Ready，B 开始采集；安全急停保留在 HUD。
  if (secondaryDown) {
    startCapture("VR B/Y");
    return;
  }
  if (thumbstickDown) {
    if (estop) {
      estop = false;
      resetEstop("VR 摇杆");
    } else {
      captureBaseCalibrationPoint("VR 右摇杆按下");
    }
    return;
  }
  if (primaryDown) {
    triggerReady("VR A/X");
  }
}

function onXrFrame(time, frame) {
  const session = frame.session;
  session.requestAnimationFrame(onXrFrame);

  const selectedHand = ui.hand.value;
  const source = Array.from(session.inputSources).find(
    (item) => item.handedness === selectedHand
  );
  const space = source && (source.gripSpace || source.targetRaySpace);
  const pose = space && frame.getPose(space, referenceSpace);
  if (!source || !pose) {
    ui.tracking.textContent = "跟踪丢失";
    ui.trigger.textContent = "0.00";
    latestCalibrationPose = null;
    drawXrStatus(session, frame, 0, false);
    send({
      type: "controller_state",
      handedness: selectedHand,
      tracking: false,
      enable: armed,
      gain: Number(ui.gain.value) / 100,
      buttons: { trigger: 0, squeeze: 0 },
    });
    return;
  }

  const p = pose.transform.position;
  const q = pose.transform.orientation;
  latestCalibrationPose = {
    timestamp_ms: performance.timeOrigin + time,
    handedness: source.handedness,
    pose: {
      position: { x: p.x, y: p.y, z: p.z },
      orientation: { x: q.x, y: q.y, z: q.z, w: q.w },
    },
  };
  const gamepad = source.gamepad;
  handleVrButtons(source, gamepad);
  const selectTrigger = selectPressedByHand.get(handKey(source)) ? 1 : 0;
  const squeezeTrigger = squeezePressedByHand.get(handKey(source)) ? 1 : 0;
  const trigger = Math.max(buttonValue(gamepad, 0), selectTrigger);
  const squeeze = Math.max(buttonValue(gamepad, 1), squeezeTrigger);
  drawXrStatus(session, frame, squeeze, true);
  const packet = {
    type: "controller_state",
    timestamp_ms: latestCalibrationPose.timestamp_ms,
    handedness: source.handedness,
    tracking: true,
    enable: armed,
    gain: Number(ui.gain.value) / 100,
    pose: latestCalibrationPose.pose,
    buttons: {
      trigger,
      squeeze,
      thumbstick: thumbstick(gamepad),
      primary: buttonPressed(gamepad, 4),
      secondary: buttonPressed(gamepad, 5),
      raw: gamepad ? Array.from(gamepad.buttons, (b) => ({
        pressed: b.pressed, touched: b.touched, value: b.value,
      })) : [],
    },
  };
  send(packet);
  ui.tracking.textContent = "正常";
  ui.trigger.textContent = squeeze.toFixed(2);
  ui.gripper.textContent = `${Math.round(trigger * 100)}%`;
  if (time - lastTelemetryAt > 100) {
    ui.telemetry.textContent =
      `hand: ${source.handedness}\n` +
      `position: [${p.x.toFixed(3)}, ${p.y.toFixed(3)}, ${p.z.toFixed(3)}]\n` +
      `quaternion: [${q.x.toFixed(3)}, ${q.y.toFixed(3)}, ${q.z.toFixed(3)}, ${q.w.toFixed(3)}]\n` +
      `armed: ${armed}  estop: ${estop}\n` +
      `VR buttons: A/X Ready  B/Y开始采集  摇杆按下标定/急停时复位\n` +
      `base calibration: ${ui.baseYaw.textContent}\n` +
      `upper trigger/gripper: ${trigger.toFixed(2)}  lower grip/deadman: ${squeeze.toFixed(2)}\n` +
      `buttons: ${rawButtonsText(gamepad)}\n` +
      `gamepad: ${gamepad ? (gamepad.mapping || "no-mapping") : "none"}`;
    lastTelemetryAt = time;
  }
}

ui.enterXr.addEventListener("click", enterXr);
window.addEventListener("beforeunload", () => {
  stopMotion();
  if (socket) socket.close();
});

detectXr().catch((error) => setMessage(error.message, true));
refreshLerobotStatus();
setInterval(refreshLerobotStatus, 1000);
setInterval(() => refreshCameraPreview(performance.now()), 300);
