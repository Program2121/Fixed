// ============================================================
// physics/sim.js — Jolt world + गाड़ी की physics (पहिये, रेत terramechanics, इंजन)
// ============================================================
// =====================================================================
//  VEHICLE SIM — Jolt (rigid body) + Bekker/Wong terramechanics (रेत)
//  Units: SI (meter, kg, N, s).  Body frame: +Z आगे, +X बाएँ, +Y ऊपर
//  एक ही Jolt-world; चालू गाड़ी Dynamic और खड़ी गाड़ियाँ Static (टक्कर के लिए)
// =====================================================================
function createPhysicsWorld(Jolt) {
  const settings = new Jolt.JoltSettings();
  const objectFilter = new Jolt.ObjectLayerPairFilterTable(2);
  objectFilter.EnableCollision(0, 1);
  objectFilter.EnableCollision(1, 1);
  const bpNM = new Jolt.BroadPhaseLayer(0), bpM = new Jolt.BroadPhaseLayer(1);
  const bpi = new Jolt.BroadPhaseLayerInterfaceTable(2, 2);
  bpi.MapObjectToBroadPhaseLayer(0, bpNM);
  bpi.MapObjectToBroadPhaseLayer(1, bpM);
  settings.mObjectLayerPairFilter = objectFilter;
  settings.mBroadPhaseLayerInterface = bpi;
  settings.mObjectVsBroadPhaseLayerFilter = new Jolt.ObjectVsBroadPhaseLayerFilterTable(bpi, 2, objectFilter, 2);
  const jolt = new Jolt.JoltInterface(settings);
  Jolt.destroy(settings);
  const ps = jolt.GetPhysicsSystem();
  return { Jolt, jolt, ps, bi: ps.GetBodyInterface() };
}

function createVehicleSim(PW, cfg, world) {
  const Jolt = PW.Jolt, bi = PW.bi;
  const G = 9.81;
  let mass = cfg.mass;
  const com = cfg.com;
  const nW0 = cfg.wheels.length;
  const k4 = 4 / nW0;                                   // 4 से ज़्यादा पहियों पर लोड बँटता है
  const wheels = cfg.wheels.map((w) => ({
    name: w.name, front: !!w.front,
    local: [w.local[0] - com[0], w.local[1] - com[1], w.local[2] - com[2]],
    R: w.R, b: w.b, Lc: Math.max(0.12, 0.9 * w.R),
    I0: w.I || 0,
    I: 1, kt: 1, ct: 1, brakeMax: 1,
    omega: 0, angle: 0, steerAng: 0, depth: 0, dig: 0, Nf: 0, N: 0, pen: 0,
    slip: 0, contact: false, spin: 0, Fl: 0, vlong: 0, cx: 0, cy: 0, cz: 0
  }));
  const nW = wheels.length;
  let hullK = mass / 1000;

  // Wheelbase और front track width (Ackermann steering के लिए)
  let zFront = 0, nFront = 0, zRear = 0, nRear = 0, xMinF = 1e9, xMaxF = -1e9;
  for (let i = 0; i < nW; i++) {
    const w = wheels[i];
    if (w.front) {
      zFront += w.local[2]; nFront++;
      if (w.local[0] < xMinF) xMinF = w.local[0];
      if (w.local[0] > xMaxF) xMaxF = w.local[0];
    } else {
      zRear += w.local[2]; nRear++;
    }
  }
  const wheelBase = Math.max(0.8, (nFront ? zFront / nFront : 1) - (nRear ? zRear / nRear : -1));
  const frontTrack = Math.max(0.4, xMaxF - xMinF);

  // बाएँ/दाएँ पहिये के जोड़े (anti-roll bar के लिए)
  const axlePairs = [];
  for (let i = 0; i + 1 < nW; i += 2) {
    if (Math.abs(wheels[i].local[2] - wheels[i + 1].local[2]) < 0.35 && wheels[i].local[0] * wheels[i + 1].local[0] < 0) {
      axlePairs.push([i, i + 1]);
    }
  }

  function applyMassProps(m) {
    mass = Math.max(100, m);
    cfg.mass = mass;
    hullK = mass / 1000;
    const mc = mass / nW;
    const stiff = cfg.stiff || 1;
    const dampMul = cfg.damp || 1;
    for (let i = 0; i < nW; i++) {
      const w = wheels[i];
      w.I = w.I0 || (w.front ? 0.016 : 0.030) * mass * w.R * w.R * k4;
      w.kt = (w.front ? 72 : 98) * mass * k4 * stiff;
      // Critical damping ζ ≈ 0.48 (ताकि गाड़ी उछले नहीं और रेत में स्थिर बैठे)
      w.ct = 0.96 * Math.sqrt(w.kt * mc) * dampMul * (w.front ? 0.9 : 1.0);
      w.brakeMax = (w.front ? 3.2 : 4.2) * mass * w.R * k4;
    }
  }
  applyMassProps(mass);

  const halfV = new Jolt.Vec3(cfg.halfExtents[0], cfg.halfExtents[1], cfg.halfExtents[2]);
  const shape = new Jolt.BoxShape(halfV, 0.02);
  const tmpPos = new Jolt.RVec3(0, 0, 0), tmpQuat = new Jolt.Quat(0, 0, 0, 1);
  const bcs = new Jolt.BodyCreationSettings(shape, tmpPos, tmpQuat, Jolt.EMotionType_Dynamic, 1);
  bcs.mOverrideMassProperties = Jolt.EOverrideMassProperties_CalculateInertia;
  bcs.mMassPropertiesOverride.mMass = mass;
  bcs.mLinearDamping = 0.02;
  bcs.mAngularDamping = 0.35;
  bcs.mAllowSleeping = false;
  bcs.mMaxLinearVelocity = 60;
  const body = bi.CreateBody(bcs);
  const bodyID = body.GetID();
  Jolt.destroy(bcs);
  let inWorld = false;
  let active = false;

  const fVec = new Jolt.Vec3(0, 0, 0), fPt = new Jolt.RVec3(0, 0, 0);
  const rotOut = new Jolt.Quat(0, 0, 0, 1), posOut = new Jolt.RVec3(0, 0, 0), zeroV = new Jolt.Vec3(0, 0, 0);
  function addForce(fx, fy, fz, px, py, pz) {
    if (!Number.isFinite(fx) || !Number.isFinite(fy) || !Number.isFinite(fz)) return;
    fVec.Set(fx, fy, fz); fPt.Set(px, py, pz);
    bi.AddForce(bodyID, fVec, fPt, Jolt.EActivation_Activate);
  }

  const eng = { state: 'off', rpm: 0, t: 0, thr: 0, load: 0, idle: cfg.idle || 900, rated: cfg.rated || 2800, gear: 1, shiftT: 0, shiftCool: 0 };
  const S = {
    p: [0, 0, 0], q: [0, 0, 0, 1], lin: [0, 0, 0], ang: [0, 0, 0],
    steer: 0, fwdSpeed: 0, pitchDeg: 0, rollDeg: 0, yaw: 0,
    hp: cfg.hp, awd: cfg.awd !== false, stuck: false, wheelSlipAvg: 0, sinkRear: 0, sinkFront: 0, lug: 0, gear: 1, dir: 1
  };
  function qrot(q, x, y, z, o) {
    const qx = q[0], qy = q[1], qz = q[2], qw = q[3];
    const tx = 2 * (qy * z - qz * y), ty = 2 * (qz * x - qx * z), tz = 2 * (qx * y - qy * x);
    o[0] = x + qw * tx + (qy * tz - qz * ty);
    o[1] = y + qw * ty + (qz * tx - qx * tz);
    o[2] = z + qw * tz + (qx * ty - qy * tx);
  }
  function readState() {
    bi.GetPositionAndRotation(bodyID, posOut, rotOut);
    S.p[0] = posOut.GetX(); S.p[1] = posOut.GetY(); S.p[2] = posOut.GetZ();
    S.q[0] = rotOut.GetX(); S.q[1] = rotOut.GetY(); S.q[2] = rotOut.GetZ(); S.q[3] = rotOut.GetW();
    const lv = bi.GetLinearVelocity(bodyID);
    S.lin[0] = lv.GetX(); S.lin[1] = lv.GetY(); S.lin[2] = lv.GetZ();
    const av = bi.GetAngularVelocity(bodyID);
    S.ang[0] = av.GetX(); S.ang[1] = av.GetY(); S.ang[2] = av.GetZ();
  }

  function zeq(Nf, w) {
    const sd = world.sand;
    const k = sd.kc / w.b + sd.kphi;
    const z = Math.pow(Math.max(Nf / (w.b * w.Lc), 0) / k, 1 / sd.n);
    return Math.min(0.45 * w.R, z);
  }
  const surf = (x, z, d) => world.surface(x, z, d);
  function normalAt(x, z, depth, o) {
    const e = 0.18;
    const nx = -(surf(x + e, z, depth) - surf(x - e, z, depth)) / (2 * e);
    const nz = -(surf(x, z + e, depth) - surf(x, z - e, depth)) / (2 * e);
    const inv = 1 / Math.sqrt(nx * nx + 1 + nz * nz);
    o[0] = nx * inv; o[1] = inv; o[2] = nz * inv;
  }

  const wf = [0, 0, 0], wn = [0, 0, 0], tv = [0, 0, 0], hp3 = [0, 0, 0];
  const bf = [0, 0, 0], bl = [0, 0, 0];
  const OFFS = [-0.6, -0.3, 0, 0.3, 0.6];
  const vmax = cfg.vmax || 7.5;
  const vmaxRev = cfg.vmaxRev || Math.min(vmax * 0.45, 4.5);
  const fadeW = cfg.fadeW || 1.5, vref = cfg.vref || 4.5, dmaxCfg = cfg.dmax || 0.62;
  const fcapPerHp = cfg.fcapPerHp || 190;
  const antiRollK = cfg.antiRoll !== undefined ? cfg.antiRoll : 0.28;

  function step(dt, ctrl) {
    if (!active) return;
    readState();
    const p = S.p, q = S.q, sd = world.sand;
    qrot(q, 0, 0, 1, bf);
    S.fwdSpeed = S.lin[0] * bf[0] + S.lin[1] * bf[1] + S.lin[2] * bf[2];
    S.yaw = Math.atan2(bf[0], bf[2]);
    S.pitchDeg = Math.asin(Math.max(-1, Math.min(1, bf[1]))) * 57.2958;
    qrot(q, 1, 0, 0, bl);
    S.rollDeg = Math.asin(Math.max(-1, Math.min(1, bl[1]))) * 57.2958;

    // ---- steering (speed-sensitive + Ackermann) ----
    const vabs = Math.abs(S.fwdSpeed);
    const dmax = dmaxCfg / (1 + Math.pow(vabs / vref, 2));
    const dT = ctrl.steer * dmax;
    const dRate = (cfg.steerRate || 1.8) * dt;
    S.steer += Math.max(-dRate, Math.min(dRate, dT - S.steer));
    const absSteer = Math.abs(S.steer);
    let angIn = 0, angOut = 0;
    if (absSteer > 1e-4) {
      const turnR = wheelBase / Math.tan(absSteer);
      const sgn = Math.sign(S.steer);
      angIn = sgn * Math.atan2(wheelBase, Math.max(0.25, turnR - frontTrack * 0.5));
      angOut = sgn * Math.atan2(wheelBase, turnR + frontTrack * 0.5);
    }

    // ---- engine state ----
    if (eng.state === 'crank') {
      eng.t += dt;
      eng.rpm += (260 + 40 * Math.sin(eng.t * 40) - eng.rpm) * Math.min(1, dt * 6);
      if (eng.t > 1.2) { eng.state = 'run'; eng.rpm = 700; }
    } else if (eng.state === 'off') {
      eng.rpm *= Math.exp(-dt * 2.2);
      if (eng.rpm < 5) eng.rpm = 0;
    }
    const running = eng.state === 'run';
    let thrT = running ? ctrl.thr : 0;
    if (eng.shiftT > 0) { eng.shiftT -= dt; thrT *= 0.15; }
    if (eng.shiftCool > 0) eng.shiftCool -= dt;
    eng.thr += (thrT - eng.thr) * Math.min(1, dt * (thrT > eng.thr ? (cfg.thrUp || 1.6) : 4));

    // ---- Pass 1: geometry, wheel contact & normal force N ----
    const maxWheelN = mass * G * 1.5;
    for (let i = 0; i < nW; i++) {
      const w = wheels[i];
      qrot(q, w.local[0], w.local[1], w.local[2], tv);
      w.hx = p[0] + tv[0]; w.hy = p[1] + tv[1]; w.hz = p[2] + tv[2];
      // Ackermann: +X बाएँ है, इसलिए S.steer > 0 (बाएँ मुड़ना) पर बायाँ पहिया अंदर होता है
      let ang = 0;
      if (w.front) {
        const isInner = (S.steer > 0 && w.local[0] > 0) || (S.steer < 0 && w.local[0] < 0);
        ang = isInner ? angIn : angOut;
      }
      w.steerAng = ang;
      qrot(q, Math.sin(ang), 0, Math.cos(ang), wf);
      normalAt(w.hx, w.hz, w.depth, wn);
      const d = wf[0] * wn[0] + wf[1] * wn[1] + wf[2] * wn[2];
      let fx = wf[0] - wn[0] * d, fy = wf[1] - wn[1] * d, fz = wf[2] - wn[2] * d;
      const fLen = Math.hypot(fx, fy, fz);
      if (fLen > 1e-5) { const fl = 1 / fLen; fx *= fl; fy *= fl; fz *= fl; }
      else { fx = 0; fy = 0; fz = 1; }
      w.fx = fx; w.fy = fy; w.fz = fz; w.nx = wn[0]; w.ny = wn[1]; w.nz = wn[2];
      w.lx = wn[1] * fz - wn[2] * fy; w.ly = wn[2] * fx - wn[0] * fz; w.lz = wn[0] * fy - wn[1] * fx;
      const hh = Math.hypot(fx, fz) || 1, dxh = fx / hh, dzh = fz / hh;
      let pen = -1e9;
      for (let k = 0; k < 5; k++) {
        const s = OFFS[k] * w.R;
        const pk = surf(w.hx + dxh * s, w.hz + dzh * s, w.depth) - (w.hy - Math.sqrt(w.R * w.R - s * s));
        if (pk > pen) pen = pk;
      }
      pen *= wn[1];
      const rx = w.hx - p[0], ry = w.hy - p[1], rz = w.hz - p[2];
      w.vx = S.lin[0] + (S.ang[1] * rz - S.ang[2] * ry);
      w.vy = S.lin[1] + (S.ang[2] * rx - S.ang[0] * rz);
      w.vz = S.lin[2] + (S.ang[0] * ry - S.ang[1] * rx);
      const vn = w.vx * wn[0] + w.vy * wn[1] + w.vz * wn[2];
      if (pen > 0) {
        w.N = Math.min(maxWheelN, Math.max(0, w.kt * pen - w.ct * vn));
        w.contact = true;
      } else {
        w.N = 0;
        w.contact = false;
      }
      w.pen = pen;
      w.tarp = world.isTarp(w.hx, w.hz);
    }

    // ---- Anti-roll bar (बाएँ-दाएँ पहियों के बीच रोल स्थिरता) ----
    if (antiRollK > 0) {
      for (let k = 0; k < axlePairs.length; k++) {
        const wL = wheels[axlePairs[k][0]], wR = wheels[axlePairs[k][1]];
        if (wL.contact && wR.contact) {
          const diff = (wL.pen - wR.pen) * antiRollK * 0.5 * (wL.kt + wR.kt);
          wL.N = Math.min(maxWheelN, Math.max(0, wL.N + diff));
          wR.N = Math.min(maxWheelN, Math.max(0, wR.N - diff));
        }
      }
    }
    for (let i = 0; i < nW; i++) {
      const w = wheels[i];
      w.Nf += (w.N - w.Nf) * Math.min(1, dt * 12);
    }

    // ---- Drivetrain & Gearbox ----
    const dir = ctrl.dir >= 0 ? 1 : -1;
    S.dir = dir;
    const hp = S.hp;
    const Fcap = fcapPerHp * hp * (dir < 0 ? 1.25 : 1.0); // रिवर्स गियर में ज़्यादा टॉर्क
    let Ravg = 0; for (let i = 0; i < nW; i++) Ravg += wheels[i].R; Ravg /= nW;
    const Tcap = Fcap * Ravg;
    const pw = hp * 745.7 * 0.82;
    let om = 0, omc = 0;
    for (let i = 0; i < nW; i++) {
      const w = wheels[i];
      if (!w.front || S.awd) { om += Math.max(0, dir * w.omega); omc++; }
    }
    om = om / Math.max(1, omc);

    // गियरबॉक्स (कार/ट्रक के लिए असली गियर-अनुपात टॉर्क + एंटी-हंटिंग कूलडाउन)
    let gearScale = 1.0;
    if (cfg.gears) {
      if (dir < 0) {
        eng.gear = 1;
        gearScale = 1.15;
      } else {
        let Gt = cfg.gears[eng.gear - 1] * cfg.finalDrive;
        let rpmW = om * Gt * 9.549;
        if (eng.shiftCool <= 0) {
          if (rpmW > cfg.shiftUp && eng.gear < cfg.gears.length) {
            eng.gear++; eng.shiftT = 0.22; eng.shiftCool = 0.40;
          } else if (rpmW < cfg.shiftDown && eng.gear > 1) {
            eng.gear--; eng.shiftT = 0.16; eng.shiftCool = 0.40;
          }
        }
        gearScale = cfg.gears[eng.gear - 1] / cfg.gears[0];
      }
      S.gear = eng.gear;
    }

    const TcapEff = Math.min(Tcap * Math.max(0.35, gearScale), pw / Math.max(om, 1.2));
    const vLim = dir > 0 ? vmax : vmaxRev;
    const vFade = dir > 0 ? fadeW : Math.min(fadeW, 1.0);
    const fade = Math.max(0, Math.min(1, (vLim - dir * S.fwdSpeed) / vFade));
    const Ttot = eng.thr * TcapEff * fade;

    let NRsum = 0;
    for (let i = 0; i < nW; i++) { const w = wheels[i]; if (!w.front || S.awd) NRsum += w.Nf * w.R; }
    for (let i = 0; i < nW; i++) {
      const w = wheels[i], driven = (!w.front || S.awd);
      w.Td = (driven && NRsum > 1 ? (w.Nf * w.R) / NRsum : 0) * Ttot * dir;
    }

    // ---- engine rpm / load ----
    if (running) {
      eng.load += ((Ttot / Math.max(1, Tcap)) * (eng.thr > 0.05 ? 1 : 0) - eng.load) * Math.min(1, dt * 5);
      let rpmT;
      if (cfg.gears) {
        const Gt = cfg.gears[eng.gear - 1] * cfg.finalDrive;
        const rpmW = om * Gt * 9.549;
        rpmT = Math.max(eng.idle + (eng.rated - eng.idle) * eng.thr * 0.25, Math.min(eng.rated * 1.05, rpmW));
      } else {
        const target = eng.idle + (eng.rated - eng.idle) * eng.thr;
        const droop = (cfg.droop || 1250) * Math.pow(Math.max(0, Math.min(1, eng.load)), 1.4) * (S.stuck ? 0.6 : 1);
        rpmT = Math.max(eng.idle, target - droop) + (S.wheelSlipAvg > 0.4 ? 250 * eng.thr : 0);
      }
      eng.rpm += (rpmT - eng.rpm) * Math.min(1, dt * (cfg.gears ? 9 : 4));
    } else eng.load *= Math.exp(-dt * 4);
    S.lug = eng.load;

    // ---- Pass 2: slip, terramechanics, brakes & forces ----
    let slipSum = 0, slipN = 0, sinkR = 0, sinkF = 0, nR = 0, nF = 0;
    const mc = mass / nW;
    const staticWheelN = mass * G / nW;
    for (let i = 0; i < nW; i++) {
      const w = wheels[i];
      const driven = (!w.front || S.awd);
      // सर्विस ब्रेक + पार्किंग ब्रेक (इंजन बंद) + इंजन ब्रेकिंग (थ्रॉटल छोड़ने पर)
      const engBrake = (running && driven && ctrl.thr < 0.05) ? (1 - eng.thr) * 0.12 : 0;
      const parkBrake = running ? 0 : 0.45;
      const bt = (ctrl.brake + parkBrake + engBrake) * w.brakeMax;

      w.omega += (w.Td / w.I) * dt;
      if (bt > 0) {
        const dw = (bt / w.I) * dt;
        if (Math.abs(w.omega) <= dw) w.omega = 0;
        else w.omega -= Math.sign(w.omega) * dw;
      }

      if (!w.contact || w.N < 1) {
        w.omega *= Math.exp(-dt * 0.4);
        w.Fl = 0; w.slip = 0; w.spin = 0; w.vlong = 0;
        w.depth += (0 - w.depth) * Math.min(1, dt * 3);
        w.dig *= Math.exp(-dt * 2);
        w.angle += w.omega * dt;
        continue;
      }

      const vlong = w.vx * w.fx + w.vy * w.fy + w.vz * w.fz;
      const vlat = w.vx * w.lx + w.vy * w.ly + w.vz * w.lz;
      let Fmax, Rc, K, Lc = w.Lc;
      if (w.tarp) {
        Fmax = 0.34 * w.N; Rc = 0.025 * w.N; K = 0.018;
        w.depth += (0 - w.depth) * Math.min(1, dt * 6);
        w.dig *= Math.exp(-dt * 4);
      } else {
        const k = sd.kc / w.b + sd.kphi;
        const zt = Math.min(0.45 * w.R, zeq(w.Nf, w) + w.dig);
        w.depth += (zt - w.depth) * Math.min(1, (Math.abs(vlong) + 0.4) * dt / 0.5);
        Fmax = w.b * Lc * sd.c + w.N * Math.tan(sd.phi);
        const rcRaw = w.b * k / (sd.n + 1) * Math.pow(Math.max(w.depth, 0), sd.n + 1) * (1 + (cfg.dragV || 0.012) * vlong * vlong);
        // अत्यधिक धँसाव पर अनंत बल से बचाव (बुलडोज़िंग कैप)
        Rc = Math.min(rcRaw, 0.85 * w.N + w.b * Lc * sd.c);
        K = sd.K;
      }

      const wr = w.omega * w.R;
      const uL = wr - vlong, uT = -vlat;
      // कम गति / ब्रेक पर सख़्त स्टैटिक ग्रिप (ढलान पर फिसलन रोकने के लिए)
      const brakingHard = (ctrl.brake > 0.5 || !running) && Math.abs(w.omega) < 0.05;
      const denFloor = brakingHard ? 0.06 : 0.25;
      const den = Math.max(Math.abs(wr), Math.abs(vlong), denFloor);
      const si = uL / den, sj = uT / den;
      const s = Math.hypot(si, sj);
      const x = s * Lc / K;
      const fr = x < 1e-3 ? x / 2 : 1 - (1 - Math.exp(-x)) / x;
      const Fm = Fmax * fr;
      let Fl = 0, Ft = 0;
      if (s > 1e-6) { Fl = Fm * si / s; Ft = Fm * sj / s; }

      // ब्रेक लॉक होने पर पहिया नहीं घूमता, इसलिए प्रभावी द्रव्यमान केवल mc है
      const mred = brakingHard ? mc : 1 / (w.R * w.R / w.I + 1 / mc);
      const limL = mred * Math.abs(uL) / dt, limT = mc * Math.abs(uT) / dt;
      Fl = Math.max(-limL, Math.min(limL, Fl));
      Ft = Math.max(-limT, Math.min(limT, Ft));

      const Rr = Math.min(Rc, mc * Math.abs(vlong) / dt) * Math.sign(vlong);
      const Fx = Fl - Rr;

      // ग्राउंड रिएक्शन टॉर्क लगाओ, लेकिन अगर ब्रेक लॉक है तो ब्रेक उसे रोक लेगा
      const netGroundT = -Fl * w.R;
      if (bt > 0 && Math.abs(w.omega) < 1e-4 && Math.abs(w.Td + netGroundT) <= bt) {
        w.omega = 0;
      } else {
        w.omega += (netGroundT / w.I) * dt;
        if (bt > 0) {
          const dwPost = (bt / w.I) * dt * 0.5;
          if (Math.abs(w.omega) <= dwPost) w.omega = 0;
          else w.omega -= Math.sign(w.omega) * dwPost;
        }
      }
      w.angle += w.omega * dt;
      w.Fl = Fl; w.slip = si; w.spin = uL; w.vlong = vlong;

      const dist = Math.max(0.15 * w.R, Math.min(w.R, w.R - w.pen / Math.max(0.25, w.ny)));
      const cx = w.hx - w.nx * dist, cy = w.hy - w.ny * dist, cz = w.hz - w.nz * dist;
      w.cx = cx; w.cy = cy; w.cz = cz;
      addForce(
        w.fx * Fx + w.lx * Ft + w.nx * w.N,
        w.fy * Fx + w.ly * Ft + w.ny * w.N,
        w.fz * Fx + w.lz * Ft + w.nz * w.N,
        cx, cy, cz
      );

      if (!w.tarp) {
        const spinning = Math.max(0, Math.abs(uL) - 0.7);
        const dr = spinning * 0.012 * Math.max(0, 1 - Math.abs(vlong) / 2.2) * Math.min(1.8, w.N / Math.max(1, staticWheelN));
        w.dig = Math.min(0.42 * w.R, w.dig + dr * dt);
        w.dig *= Math.exp(-Math.abs(vlong) * dt / 0.9);
        world.deform(cx, cz, w.fx, w.fz, w.b, Lc, w.depth, dr, spinning, w.N, dt, w.front);
        if (world.spray) {
          if (spinning > 0.8) world.spray(cx, cy, cz, -w.fx * Math.sign(uL), -w.fz * Math.sign(uL), spinning, dt, w.N);
          if (world.dust) world.dust(cx, cy, cz, w.fx, w.fz, Math.abs(vlong), spinning, dt, w.b);
        }
      }
      slipSum += Math.abs(si); slipN++;
      if (w.front) { sinkF += w.depth; nF++; } else { sinkR += w.depth; nR++; }
    }
    S.wheelSlipAvg = slipN ? slipSum / slipN : 0;
    S.sinkRear = nR ? sinkR / nR : 0; S.sinkFront = nF ? sinkF / nF : 0;
    S.stuck = (eng.thr > 0.6 && Math.abs(S.fwdSpeed) < 0.35 && S.wheelSlipAvg > 0.5);

    // ---- hull contacts (capped ताकि गाड़ी हवा में न उछले) ----
    const maxHullFn = mass * G * 4.0;
    for (let i = 0; i < cfg.hull.length; i++) {
      const h = cfg.hull[i];
      qrot(q, h[0] - com[0], h[1] - com[1], h[2] - com[2], hp3);
      const X = p[0] + hp3[0], Y = p[1] + hp3[1], Z = p[2] + hp3[2];
      const pen = surf(X, Z, 0) - Y;
      if (pen > 0) {
        normalAt(X, Z, 0, wn);
        const vx = S.lin[0] + (S.ang[1] * hp3[2] - S.ang[2] * hp3[1]);
        const vy = S.lin[1] + (S.ang[2] * hp3[0] - S.ang[0] * hp3[2]);
        const vz = S.lin[2] + (S.ang[0] * hp3[1] - S.ang[1] * hp3[0]);
        const vn = vx * wn[0] + vy * wn[1] + vz * wn[2];
        const Fn = Math.min(maxHullFn, Math.max(0, 60000 * hullK * pen - 5000 * hullK * vn));
        const tx = vx - wn[0] * vn, ty = vy - wn[1] * vn, tz = vz - wn[2] * vn;
        const tl = Math.hypot(tx, ty, tz) || 1;
        const Ff = Math.min(0.6 * Fn, 2500 * hullK * tl);
        addForce(wn[0] * Fn - tx / tl * Ff, wn[1] * Fn - ty / tl * Ff, wn[2] * Fn - tz / tl * Ff, X, Y, Z);
      }
    }

    // ---- खेत की सीमा (capped impulse) ----
    const maxBoundF = mass * G * 3.5;
    for (let i = 0; i < nW; i++) {
      const w = wheels[i], b = world.boundary(w.hx, w.hz);
      if (b) {
        const vOut = -(w.vx * b.nx + w.vz * b.nz);
        const F = Math.min(maxBoundF, Math.max(0, 40000 * hullK * b.dist + 9000 * hullK * vOut));
        addForce(b.nx * F, 0, b.nz * F, w.hx, w.hy, w.hz);
      }
    }
    PW.jolt.Step(dt, 1);
  }

  // ---- गाड़ी को world में रखना / पार्क करना (पार्क की गई गाड़ियाँ Static obstacle बनी रहती हैं) ----
  function placeAt(xm, zm, yaw) {
    const gy = surf(xm, zm, 0);
    const q = [0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2)];
    // सबसे नीचे वाले पहिये के तल (local.y - R) से सही spawn ऊँचाई
    let minBot = 1e9;
    for (let i = 0; i < nW; i++) {
      const bot = wheels[i].local[1] - wheels[i].R;
      if (bot < minBot) minBot = bot;
    }
    const y = gy - minBot + 0.02;
    tmpPos.Set(xm, y, zm); tmpQuat.Set(q[0], q[1], q[2], q[3]);
    bi.SetPositionAndRotation(bodyID, tmpPos, tmpQuat, Jolt.EActivation_Activate);
    bi.SetLinearAndAngularVelocity(bodyID, zeroV, zeroV);
    S.p[0] = xm; S.p[1] = y; S.p[2] = zm; S.q[0] = q[0]; S.q[1] = q[1]; S.q[2] = q[2]; S.q[3] = q[3]; S.yaw = yaw;
    S.lin[0] = 0; S.lin[1] = 0; S.lin[2] = 0; S.ang[0] = 0; S.ang[1] = 0; S.ang[2] = 0;
  }
  function activate(xm, zm, yaw, keepPose) {
    if (!inWorld) {
      bi.AddBody(bodyID, Jolt.EActivation_Activate);
      inWorld = true;
    } else if (!active) {
      bi.SetMotionType(bodyID, Jolt.EMotionType_Dynamic, Jolt.EActivation_Activate);
      bi.SetObjectLayer(bodyID, 1);
    }
    active = true;
    if (keepPose) {
      tmpPos.Set(S.p[0], S.p[1] + 0.03, S.p[2]); tmpQuat.Set(S.q[0], S.q[1], S.q[2], S.q[3]);
      bi.SetPositionAndRotation(bodyID, tmpPos, tmpQuat, Jolt.EActivation_Activate);
      bi.SetLinearAndAngularVelocity(bodyID, zeroV, zeroV);
      wheels.forEach(w => { w.omega = 0; });
    } else {
      placeAt(xm, zm, yaw);
      wheels.forEach(w => {
        w.omega = 0; w.dig = 0; w.Nf = mass * G / nW; w.depth = zeq(w.Nf, w); w.N = w.Nf; w.angle = 0; w.steerAng = 0;
      });
    }
    S.steer = 0; eng.thr = 0; eng.gear = 1; eng.shiftT = 0; eng.shiftCool = 0;
  }
  function deactivate() {
    if (!active) return;
    readState();
    bi.SetLinearAndAngularVelocity(bodyID, zeroV, zeroV);
    bi.SetMotionType(bodyID, Jolt.EMotionType_Static, Jolt.EActivation_DontActivate);
    bi.SetObjectLayer(bodyID, 0);
    active = false;
    eng.state = 'off'; eng.rpm = 0; eng.load = 0; eng.thr = 0;
  }
  function startEngine() { if (eng.state === 'off') { eng.state = 'crank'; eng.t = 0; } }
  function stopEngine() { if (eng.state !== 'off') eng.state = 'off'; }
  function setMass(m) {
    applyMassProps(m);
    const mp = body.GetMotionProperties();
    if (mp) mp.ScaleToMass(mass);
  }
  function destroy() {
    if (inWorld) bi.RemoveBody(bodyID);
    bi.DestroyBody(bodyID);
    [halfV, tmpPos, tmpQuat, fVec, fPt, rotOut, posOut, zeroV].forEach(o => Jolt.destroy(o));
  }
  return { step, activate, deactivate, startEngine, stopEngine, setMass, destroy, wheels, eng, S, cfg, get active() { return active; } };
}
