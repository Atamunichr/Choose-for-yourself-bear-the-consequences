'use strict';
var leftMix=1, MAX_LINEAR=.1, MAX_ANGULAR=.5;
  function smoothstep(edge0, edge1, x) {
    if (edge1 <= edge0) return x < edge0 ? 0 : 1;
    var t = Math.max(0, Math.min(1, (x - edge0) / (edge1 - edge0)));
    return t * t * (3 - 2 * t);
  }

  function applyRadialDeadzone(x, y, deadzone) {
    var len = Math.hypot(x, y);
    if (len <= deadzone) return null;
    var scaled = Math.min(1, (len - deadzone) / (1 - deadzone));
    var k = scaled / len;
    return { x: x * k, y: y * k, len: scaled };
  }

  function applyAxisDeadzone(value, deadzone) {
    var a = Math.abs(value);
    if (a <= deadzone) return 0;
    return (value < 0 ? -1 : 1) * Math.min(1, (a - deadzone) / (1 - deadzone));
  }

  function leftVectorFromAxes(x, y, deadzone) {
    // 左摇杆：上下和左右用独立的死区/缩放，互不抢幅度。
    // vx 只由上下（y）决定 => 同时转弯时线速度仍可达到上限；wz 只加转向。
    var dx = applyAxisDeadzone(x, deadzone);
    var dy = applyAxisDeadzone(y, deadzone);
    if (dx === 0 && dy === 0) return null;

    var len = Math.min(1, Math.hypot(dx, dy));
    var angleFraction = Math.atan2(Math.abs(dx), Math.abs(dy)) / (Math.PI / 2);
    var turnWeight;
    if (leftMix <= 0) {
      turnWeight = angleFraction > 0.5 ? 1 : 0;   // 原来的主方向硬切换
    } else {
      turnWeight = smoothstep(0.5 - 0.5 * leftMix, 0.5 + 0.5 * leftMix, angleFraction);
    }
    return {
      vx: dy,  // 不再乘 (1-turnWeight)，转向不从线速度里扣
      vy: 0,
      wz: (dx < 0 ? 1 : -1) * len * turnWeight
    };
  }

  function rightVectorFromAxes(x, y, deadzone) {
    // 右摇杆：完整 2D 平移。上=前进(+x)，左=左移(+y)；x 右为正，所以要取负号给 vy。
    var d = applyRadialDeadzone(x, y, deadzone);
    if (!d) return null;
    return { vx: d.y, vy: -d.x, wz: 0 };
  }

  function getGamepad() {
    if (!navigator.getGamepads) return null;
    var pads;
    try { pads = navigator.getGamepads(); } catch (err) { return null; }
    for (var i = 0; i < pads.length; i++) {
      if (pads[i] && pads[i].connected) return pads[i];
    }
    return null;
  }

  var sim = { x: 0.0, y: 0.0, yaw: Math.PI / 2, trail: [], lastTime: null, hitEdge: false };
  var SIM_SCALE = 270;
  var SIM_CENTER = 450;
  var SIM_HALF = 1.5;
  var SIM_RADIUS = 0.16;
  var simCanvas = document.getElementById('simcanvas');
  var simCtx = simCanvas.getContext('2d');
  var simStatsEl = document.getElementById('simstats');

  function simTwist(cmd) {
    return { vx: MAX_LINEAR * cmd.vx, vy: MAX_LINEAR * cmd.vy, wz: MAX_ANGULAR * cmd.wz };
  }

  function simHeadingDeg() {
    var d = sim.yaw * 180 / Math.PI;
    while (d < 0) d += 360;
    while (d >= 360) d -= 360;
    return Math.round(d);
  }

  function simUpdateStats() {
    simStatsEl.textContent = '世界坐标 x = ' + sim.x.toFixed(2) + ' m · y = ' + sim.y.toFixed(2)
      + ' m · 朝向 = ' + simHeadingDeg() + '°' + (sim.hitEdge ? ' · 到边界' : '');
  }

  function simStep(cmd, dt) {
    var v = simTwist(cmd);
    var c = Math.cos(sim.yaw);
    var s = Math.sin(sim.yaw);
    var wx = v.vx * c - v.vy * s;
    var wy = v.vx * s + v.vy * c;

    var oldX = sim.x;
    var oldY = sim.y;
    sim.x += wx * dt;
    sim.y += wy * dt;
    sim.yaw += v.wz * dt;
    while (sim.yaw > Math.PI) sim.yaw -= Math.PI * 2;
    while (sim.yaw < -Math.PI) sim.yaw += Math.PI * 2;

    var lim = SIM_HALF - SIM_RADIUS;
    sim.hitEdge = false;
    if (sim.x > lim) { sim.x = lim; sim.hitEdge = true; }
    if (sim.x < -lim) { sim.x = -lim; sim.hitEdge = true; }
    if (sim.y > lim) { sim.y = lim; sim.hitEdge = true; }
    if (sim.y < -lim) { sim.y = -lim; sim.hitEdge = true; }

    if (Math.hypot(sim.x - oldX, sim.y - oldY) > 0.002) {
      sim.trail.push([sim.x, sim.y]);
      if (sim.trail.length > 600) sim.trail.shift();
    }
    simUpdateStats();
  }

  function simRender() {
    var ctx = simCtx;
    var size = simCanvas.width;
    ctx.clearRect(0, 0, size, size);
    ctx.fillStyle = '#08121e';
    ctx.fillRect(0, 0, size, size);

    ctx.strokeStyle = 'rgba(58,88,112,.55)';
    ctx.lineWidth = 1;
    for (var i = -3; i <= 3; i++) {
      var p = SIM_CENTER + i * 0.5 * SIM_SCALE;
      ctx.beginPath(); ctx.moveTo(p, 45); ctx.lineTo(p, 855); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(45, p); ctx.lineTo(855, p); ctx.stroke();
    }
    ctx.strokeStyle = '#3a5c7b';
    ctx.lineWidth = 3;
    ctx.strokeRect(SIM_CENTER - SIM_HALF * SIM_SCALE, SIM_CENTER - SIM_HALF * SIM_SCALE,
                   SIM_HALF * SIM_SCALE * 2, SIM_HALF * SIM_SCALE * 2);

    if (sim.trail.length > 1) {
      ctx.beginPath();
      for (var t = 0; t < sim.trail.length; t++) {
        var sx = SIM_CENTER + sim.trail[t][0] * SIM_SCALE;
        var sy = SIM_CENTER - sim.trail[t][1] * SIM_SCALE;
        if (t === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
      }
      ctx.strokeStyle = 'rgba(88,224,193,.45)';
      ctx.lineWidth = 2;
      ctx.stroke();
    }

    function bodyPoint(a, b) {
      // a: 沿车头方向的距离，b: 朝左的距离（和 Twist 的 x/y 约定一致）
      var wx = sim.x + a * Math.cos(sim.yaw) - b * Math.sin(sim.yaw);
      var wy = sim.y + a * Math.sin(sim.yaw) + b * Math.cos(sim.yaw);
      return [SIM_CENTER + wx * SIM_SCALE, SIM_CENTER - wy * SIM_SCALE];
    }

    var L = 0.30, B = 0.22;
    var corners = [[L / 2, B / 2], [L / 2, -B / 2], [-L / 2, -B / 2], [-L / 2, B / 2]];
    ctx.beginPath();
    for (var n = 0; n < corners.length; n++) {
      var pt = bodyPoint(corners[n][0], corners[n][1]);
      if (n === 0) ctx.moveTo(pt[0], pt[1]); else ctx.lineTo(pt[0], pt[1]);
    }
    ctx.closePath();
    ctx.fillStyle = '#259a88';
    ctx.fill();
    ctx.strokeStyle = '#bdf7e8';
    ctx.lineWidth = 3;
    ctx.stroke();

    var tip = bodyPoint(L / 2 + 0.05, 0);
    var al = bodyPoint(L / 2 - 0.02, B / 3);
    var ar = bodyPoint(L / 2 - 0.02, -B / 3);
    ctx.beginPath(); ctx.moveTo(tip[0], tip[1]); ctx.lineTo(al[0], al[1]); ctx.lineTo(ar[0], ar[1]); ctx.closePath();
    ctx.fillStyle = '#eafff9';
    ctx.fill();
  }

  function simReset() {
    sim.x = 0.0;
    sim.y = 0.0;
    sim.yaw = Math.PI / 2;
    sim.trail = [];
    sim.lastTime = null;
    sim.hitEdge = false;
    simUpdateStats();
    simRender();
  }
