"use strict";

const $ = (id) => document.getElementById(id);
const ui = {
  wsUrl: $("wsUrl"),
  connect: $("connectButton"),
  enterXr: $("enterXrButton"),
  arm: $("armButton"),
  estop: $("estopButton"),
  resetEstop: $("resetEstopButton"),
  gain: $("gainSlider"),
  gainValue: $("gainValue"),
  hand: $("handSelect"),
  badge: $("connectionBadge"),
  secure: $("secureState"),
  xr: $("xrState"),
  tracking: $("trackingState"),
  trigger: $("triggerState"),
  telemetry: $("telemetry"),
  message: $("message"),
  canvas: $("xrCanvas"),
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
let selectPressedByHand = new Map();
let squeezePressedByHand = new Map();
let lastVrButtonsByHand = new Map();

const defaultScheme = location.protocol === "https:" ? "wss:" : "ws:";
ui.wsUrl.value = `${defaultScheme}//${location.host}/ws`;
ui.secure.textContent = window.isSecureContext ? "安全" : "不安全";

function setMessage(text, isError = false) {
  ui.message.textContent = text;
  ui.message.style.color = isError ? "#ff9b9b" : "";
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
    setMessage("Bridge 已连接。进入 VR 后，先使能，再按住 Trigger 运动。");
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
    } else if (reply.type === "ack") {
      estop = Boolean(reply.estop);
      if (reply.reason === "estop") armed = false;
      updateArmButton();
    }
  });
}

function updateArmButton() {
  ui.arm.textContent = armed ? "已使能" : "使能";
  ui.arm.classList.toggle("armed", armed);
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
ui.estop.addEventListener("click", () => {
  armed = false;
  estop = true;
  updateArmButton();
  send({ type: "estop" });
  setMessage("软件急停已锁存，输出为零。", true);
});
ui.resetEstop.addEventListener("click", () => {
  armed = false;
  updateArmButton();
  if (send({ type: "reset_estop" })) {
    setMessage("软件急停已复位；需重新点击使能。");
  }
});
ui.gain.addEventListener("input", () => {
  ui.gainValue.textContent = `${ui.gain.value}%`;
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
  const supported = await navigator.xr.isSessionSupported("immersive-vr");
  ui.xr.textContent = supported ? "可用" : "不可用";
  ui.enterXr.disabled = !supported;
}

async function enterXr() {
  if (xrSession) {
    await xrSession.end();
    return;
  }
  try {
    xrSession = await navigator.xr.requestSession("immersive-vr", {
      optionalFeatures: ["local-floor", "bounded-floor", "dom-overlay"],
      domOverlay: { root: document.body },
    });
    gl = ui.canvas.getContext("webgl", {
      alpha: false,
      antialias: false,
      preserveDrawingBuffer: false,
    });
    await gl.makeXRCompatible();
    xrSession.updateRenderState({
      baseLayer: new XRWebGLLayer(xrSession, gl, {
        alpha: false,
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
      updateArmButton();
      stopMotion();
      ui.enterXr.textContent = "进入 VR";
      ui.tracking.textContent = "未跟踪";
      ui.trigger.textContent = "0.00";
    });
    ui.enterXr.textContent = "退出 VR";
    const overlayType = xrSession.domOverlayState
      ? xrSession.domOverlayState.type
      : "不可用";
    setMessage(
      `已进入 VR。DOM overlay: ${overlayType}；按住 Trigger 作为 deadman。`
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

function drawXrStatus(session, frame, trigger, hasPose) {
  const layer = session.renderState.baseLayer;
  const pose = frame.getViewerPose(referenceSpace);
  gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);

  const bg = estop
    ? [0.42, 0.03, 0.05, 1]
    : trigger > 0.5
      ? [0.03, 0.23, 0.10, 1]
      : armed
        ? [0.03, 0.14, 0.18, 1]
        : [0.025, 0.075, 0.095, 1];

  if (pose) {
    for (const view of pose.views) {
      const viewport = layer.getViewport(view);
      gl.viewport(viewport.x, viewport.y, viewport.width, viewport.height);
      gl.scissor(viewport.x, viewport.y, viewport.width, viewport.height);
      gl.enable(gl.SCISSOR_TEST);
      gl.clearColor(bg[0], bg[1], bg[2], bg[3]);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

      // 一个无需 shader 的简易状态条：蓝=已使能，绿=Trigger 按下，红=急停/丢跟踪。
      const barWidth = Math.max(8, Math.floor(viewport.width * 0.38));
      const barHeight = Math.max(8, Math.floor(viewport.height * 0.018));
      const x = viewport.x + Math.floor((viewport.width - barWidth) / 2);
      const y = viewport.y + Math.floor(viewport.height * 0.12);
      gl.scissor(x, y, barWidth, barHeight);
      if (estop || !hasPose) {
        gl.clearColor(0.95, 0.10, 0.12, 1);
      } else if (trigger > 0.5) {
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
    gl.clearColor(bg[0], bg[1], bg[2], bg[3]);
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
  // DOM overlay 不可用时，在 VR 里也能完成安全闭环操作。
  if (secondaryDown) {
    armed = false;
    estop = true;
    updateArmButton();
    send({ type: "estop" });
    setMessage("VR 手柄 B/Y：软件急停已锁存。", true);
    return;
  }
  if (thumbstickDown) {
    armed = false;
    estop = false;
    updateArmButton();
    send({ type: "reset_estop" });
    setMessage("VR 手柄摇杆按下：软件急停已复位，需重新使能。");
    return;
  }
  if (primaryDown) {
    setArmed(!armed, "VR 手柄 A/X");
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
    drawXrStatus(session, frame, 0, false);
    send({
      type: "controller_state",
      handedness: selectedHand,
      tracking: false,
      enable: armed,
      gain: Number(ui.gain.value) / 100,
      buttons: { trigger: 0 },
    });
    return;
  }

  const p = pose.transform.position;
  const q = pose.transform.orientation;
  const gamepad = source.gamepad;
  handleVrButtons(source, gamepad);
  const selectTrigger = selectPressedByHand.get(handKey(source)) ? 1 : 0;
  const squeezeTrigger = squeezePressedByHand.get(handKey(source)) ? 1 : 0;
  const trigger = Math.max(buttonValue(gamepad, 0), selectTrigger);
  const squeeze = Math.max(buttonValue(gamepad, 1), squeezeTrigger);
  drawXrStatus(session, frame, trigger, true);
  const packet = {
    type: "controller_state",
    timestamp_ms: performance.timeOrigin + time,
    handedness: source.handedness,
    tracking: true,
    enable: armed,
    gain: Number(ui.gain.value) / 100,
    pose: {
      position: { x: p.x, y: p.y, z: p.z },
      orientation: { x: q.x, y: q.y, z: q.z, w: q.w },
    },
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
  ui.trigger.textContent = trigger.toFixed(2);
  if (time - lastTelemetryAt > 100) {
    ui.telemetry.textContent =
      `hand: ${source.handedness}\n` +
      `position: [${p.x.toFixed(3)}, ${p.y.toFixed(3)}, ${p.z.toFixed(3)}]\n` +
      `quaternion: [${q.x.toFixed(3)}, ${q.y.toFixed(3)}, ${q.z.toFixed(3)}, ${q.w.toFixed(3)}]\n` +
      `armed: ${armed}  estop: ${estop}\n` +
      `VR buttons: A/X使能  B/Y急停  摇杆按下复位\n` +
      `trigger: ${trigger.toFixed(2)}  grip: ${squeeze.toFixed(2)}\n` +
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
