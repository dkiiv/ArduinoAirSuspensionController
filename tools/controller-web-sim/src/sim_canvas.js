  // Shared canvas/touch/SIM boilerplate for both shells (inlined by build.sh).
  var mod = null, lastGen = -1, lastT = 0;
  var touchDown = false, releaseAt = 0, lastX = 0, lastY = 0;
  var lastToast = '';
  var lastStepAt = 0, errorLogged = false;

  function paint() {
    var ptr = mod._sim_fb_ptr();
    var u8 = mod.HEAPU8;
    var src = new Uint16Array(u8.buffer, ptr, W * H);
    var d = img.data;
    for (var i = 0, o = 0; i < W * H; i++, o += 4) {
      var v = src[i];
      d[o] = ((v >> 11) & 31) * 255 / 31 | 0;
      d[o + 1] = ((v >> 5) & 63) * 255 / 63 | 0;
      d[o + 2] = (v & 31) * 255 / 31 | 0;
      d[o + 3] = 255;
    }
    ctx.putImageData(img, 0, 0);
  }

  function step(t) {
    if (!mod) return;
    if (t - lastStepAt < 8) return;
    lastStepAt = t;
    try {
      var dt = lastT ? Math.min(100, t - lastT) : 16;
      lastT = t;
      if (touchDown && releaseAt && t >= releaseAt) {
        mod._sim_touch(0, lastX, lastY);
        touchDown = false; releaseAt = 0;
      }
      mod._sim_tick(Math.round(dt));
      var gen = mod._sim_frame_gen();
      if (gen !== lastGen) { lastGen = gen; paint(); }
      if (typeof simStepHook === 'function') simStepHook();
    } catch (e) {
      if (!errorLogged) {
        errorLogged = true;
        console.error(e);
        if (typeof simErrorHook === 'function') simErrorHook(e);
      }
    }
  }
  function frame(t) { step(t); requestAnimationFrame(frame); }
  function fallbackTick() {
    // rAF is paused in hidden tabs / headless capture; keep the simulator stepping there too.
    var now = performance.now();
    if (now - lastStepAt > 60) step(now);
  }

  function toCanvas(e) {
    var r = canvas.getBoundingClientRect();
    return [
      Math.max(0, Math.min(W - 1, Math.round((e.clientX - r.left) * W / r.width))),
      Math.max(0, Math.min(H - 1, Math.round((e.clientY - r.top) * H / r.height)))
    ];
  }
  canvas.addEventListener('pointerdown', function (e) {
    e.preventDefault();
    try { canvas.setPointerCapture(e.pointerId); } catch (_) {}
    var p = toCanvas(e); lastX = p[0]; lastY = p[1];
    touchDown = true; releaseAt = 0;
    if (mod) mod._sim_touch(1, lastX, lastY);
  });
  canvas.addEventListener('pointermove', function (e) {
    if (!touchDown) return;
    var p = toCanvas(e); lastX = p[0]; lastY = p[1];
    if (mod) mod._sim_touch(1, lastX, lastY);
  });
  function endTouch() {
    if (!touchDown) return;
    releaseAt = performance.now() + 80; // let LVGL's input timer see the press
  }
  canvas.addEventListener('pointerup', endTouch);
  canvas.addEventListener('pointercancel', endTouch);
  canvas.addEventListener('contextmenu', function (e) { e.preventDefault(); });

  function simTouch(x, y, pressed) { if (mod) mod._sim_touch(pressed === undefined ? 1 : (pressed ? 1 : 0), x, y); }
  function simPress(x, y) {
    lastX = x; lastY = y; touchDown = true; releaseAt = 0;
    if (mod) mod._sim_touch(1, x, y);
  }
  function simRelease(x, y) {
    lastX = x; lastY = y; touchDown = false; releaseAt = 0;
    if (mod) mod._sim_touch(0, x, y);
  }
  function simState() { return mod ? JSON.parse(mod.UTF8ToString(mod._sim_state_json())) : null; }
  function simModule() { return mod; }
  // Deterministic time pump (tests / capture): runs `ms` of simulated time now, ignoring rAF,
  // which browsers pause in hidden tabs. Fires the same touch releases the real loop would.
  function advanceSim(ms) {
    if (!mod) return;
    var n = Math.max(1, Math.round(ms / 16)), dt = Math.round(ms / n);
    for (var i = 0; i < n; i++) {
      if (touchDown && releaseAt) {
        mod._sim_touch(0, lastX, lastY); touchDown = false; releaseAt = 0;
      }
      mod._sim_tick(dt);
      var gen = mod._sim_frame_gen();
      if (gen !== lastGen) { lastGen = gen; paint(); }
    }
    if (typeof simStepHook === 'function') simStepHook();
  }
