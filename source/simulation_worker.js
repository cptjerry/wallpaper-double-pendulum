let moduleInstance = null;
let api = null;
let booting = null;
let generation = 0;
let queueCount = 0;
let filling = false;
let currentCfg = null;
let currentRenderLengths = { l1Vis: 0.5, l2Vis: 1.0 };
let frameCounter = 0;
let previousGeometry = null;
let halted = false;
let retryCount = 0;

const DEFAULT_BUFFER_CONFIG = Object.freeze({ lowWater: 96, highWater: 192, chunkSize: 12 });
let bufferConfig = { ...DEFAULT_BUFFER_CONFIG };
const SOLVER_MODE_IDS = { lagrange: 0, hamilton_left: 1, hamilton_right: 2 };
const INIT_MODE_IDS = { pair: 0, left: 1, right: 2 };
const CWRAP_SPECS = {
  initDefault: ['mcld_wallpaper_init_default', 'number', ['number']],
  configure: ['mcld_wallpaper_configure', null, ['number', 'number', 'number', 'number', 'number', 'number']],
  configSetReal: ['mcld_wallpaper_config_set_real', null, ['number', 'number', 'number']],
  configSetInt: ['mcld_wallpaper_config_set_int', null, ['number', 'number']],
  paramSet: ['mcld_wallpaper_param_set', null, ['number', 'number']],
  applyInit: ['mcld_wallpaper_apply_init', 'number', []],
  restoreMeta: ['mcld_wallpaper_restore_meta', null, ['number', 'number']],
  restoreSetHex: ['mcld_wallpaper_restore_set_hex', 'number', ['number', 'number', 'string']],
  restoreMetaHex: ['mcld_wallpaper_restore_meta_hex', 'number', ['string', 'string']],
  persistGetHex: ['mcld_wallpaper_persist_get_hex', 'string', ['number', 'number']],
  persistRealBytes: ['mcld_wallpaper_real_byte_size', 'number', []],
  applyRestore: ['mcld_wallpaper_apply_restore', 'number', []],
  stepN: ['mcld_wallpaper_step_n', 'number', ['number']],
  setRenderLengths: ['mcld_wallpaper_set_visual_lengths', null, ['number', 'number']],
  geometryAt: ['mcld_wallpaper_geometry_at', 'number', ['number']],
  getTime: ['mcld_wallpaper_get_time', 'number', []],
  getLastLibRc: ['mcld_wallpaper_get_last_lib_rc', 'number', []],
  getLastResidual: ['mcld_wallpaper_get_last_residual', 'number', []],
  getLastNiters: ['mcld_wallpaper_get_last_niters', 'number', []],
  yAt: ['mcld_wallpaper_y_at', 'number', ['number']],
  zAt: ['mcld_wallpaper_z_at', 'number', ['number']],
  pAt: ['mcld_wallpaper_p_at', 'number', ['number']],
  getPotentialInitial: ['mcld_wallpaper_get_potential_initial', 'number', []],
  getEnergyInitial: ['mcld_wallpaper_get_energy_initial', 'number', []],
  getEnergyCurrent: ['mcld_wallpaper_get_energy_current', 'number', []],
  getQErr: ['mcld_wallpaper_get_qerr', 'number', []],
  getQ1Err: ['mcld_wallpaper_get_q1err', 'number', []],
  getQ2Err: ['mcld_wallpaper_get_q2err', 'number', []],
};

function post(type, extra = {}) { self.postMessage({ type, ...extra }); }
function sanitizeBufferConfig(raw) {
  const lowWaterRaw = Math.max(1, Number(raw?.lowWater) || DEFAULT_BUFFER_CONFIG.lowWater);
  const highWaterRaw = Math.max(lowWaterRaw + 1, Number(raw?.highWater) || DEFAULT_BUFFER_CONFIG.highWater);
  const chunkSizeRaw = Math.max(1, Number(raw?.chunkSize) || DEFAULT_BUFFER_CONFIG.chunkSize);
  const lowWater = Math.max(24, Math.min(4096, Math.round(lowWaterRaw)));
  const highWater = Math.max(lowWater + 8, Math.min(8192, Math.round(highWaterRaw)));
  const chunkSize = Math.max(4, Math.min(48, Math.round(chunkSizeRaw), highWater));
  return { lowWater, highWater, chunkSize };
}

function readArray(length, getter) {
  const out = new Array(length);
  for (let i = 0; i < length; i += 1) out[i] = getter(i);
  return out;
}
function hypot3(a) { return Math.hypot(a[0], a[1], a[2]); }
async function ensureApi(simDt = 1 / 240) {
  if (api) return api;
  if (booting) return booting;
  booting = (async () => {
    try {
      importScripts('./mcld_solver.js');
      const factory = self.createMcldModule;
      if (typeof factory !== 'function') throw new Error('No global createMcldModule found in worker');
      moduleInstance = await factory();
      if (!moduleInstance || !moduleInstance.cwrap) throw new Error('Loaded module has no cwrap');
      api = {};
      for (const [key, spec] of Object.entries(CWRAP_SPECS)) {
        api[key] = moduleInstance.cwrap(spec[0], spec[1], spec[2]);
      }
      const rc = api.initDefault(simDt);
      if (rc !== 0) throw new Error(`solver init failed: ${rc}`);
      post('ready');
      return api;
    } catch (err) {
      post('unavailable', { message: err && err.message ? err.message : String(err) });
      throw err;
    }
  })();
  return booting;
}

function pushConfigArray(slot, values) {
  for (let i = 0; i < values.length; i += 1) api.configSetReal(slot, i, Number(values[i]) || 0);
}

function readPersistSnapshot() {
  const qHex = new Array(8);
  const pHex = new Array(6);
  for (let i = 0; i < 8; i += 1) qHex[i] = api.persistGetHex(0, i);
  for (let i = 0; i < 6; i += 1) pHex[i] = api.persistGetHex(1, i);
  return {
    qHex,
    pHex,
    tHex: api.persistGetHex(2, 0),
    HHex: api.persistGetHex(3, 0),
  };
}
function configureOptions(cfg,limit) {
  api.configure(
    SOLVER_MODE_IDS[cfg.solverMode],
    INIT_MODE_IDS[cfg.initMode],
    Number(cfg.simDt),
    Number(limit),
    Number(cfg.tol),
    Number(cfg.beta),
  );
}
function configureSolver(cfg) {
  configureOptions(cfg,cfg.maxIter);
  for (let i = 0; i < cfg.params.length; i += 1) api.paramSet(i, Number(cfg.params[i]) || 0);
  pushConfigArray(0, cfg.yPrev);
  pushConfigArray(1, cfg.yCur);
  pushConfigArray(2, cfg.pLeft);
  pushConfigArray(3, cfg.pRight);
  pushConfigArray(6, cfg.angularVelocity || [0, 0, 0, 0, 0, 0]);
  api.configSetInt(0, cfg.angularVelocity ? 1 : 0);
}
function pushRestoreState(saved) {
  if (!saved) return;
  const hasHex = Array.isArray(saved.qHex) && saved.qHex.length === 8
    && Array.isArray(saved.pHex) && saved.pHex.length === 6
    && typeof saved.tHex === 'string'
    && typeof saved.HHex === 'string';
  if (hasHex) {
    for (let i = 0; i < 8; i += 1) if(!api.restoreSetHex(0, i, saved.qHex[i])) throw Error('Invalid saved quaternion');
    for (let i = 0; i < 6; i += 1) if(!api.restoreSetHex(1, i, saved.pHex[i])) throw Error('Invalid saved momentum');
    if(!api.restoreMetaHex(saved.tHex, saved.HHex)) throw Error('Invalid saved metadata');
    return;
  }
  pushConfigArray(4, saved.q);
  pushConfigArray(5, saved.p);
  api.restoreMeta(Number(saved.t) || 0, Number(saved.H) || 0);
}
function readGeom() { return readArray(27, api.geometryAt); }
function readY() { return readArray(8, api.yAt); }
function readZ() { return readArray(6, api.zAt); }
function readP() { return readArray(6, api.pAt); }

// World displacement over the accepted interval. Rod lengths are physical,
// so resizing the wallpaper does not change its colour scale.
function speeds(prev,g,dt,params) {
  const tip=[0,0,0], joint=[0,0,0];
  for(let k=0;k<3;k++) {
    joint[k]=params[0]*(g[9+k]-prev[9+k]);
    tip[k]=joint[k]+params[1]*(g[18+k]-prev[18+k]);
  }
  return {v1:hypot3(joint)/dt, v2:hypot3(tip)/dt};
}

function advance(cfg) {
  let rc=api.stepN(1);
  const retryLimit=Number(cfg.retryMaxIter ?? 12);
  if (rc===1 && retryLimit>cfg.maxIter) {
    retryCount++;
    configureOptions(cfg,retryLimit);
    try { rc=api.stepN(1); }
    finally { configureOptions(cfg,cfg.maxIter); }
  }
  if (rc!==0 || api.getLastLibRc()!==1) {
    const r=api.getLastResidual().toExponential(3);
    throw new Error('LGVI paused at t='+api.getTime().toFixed(6)+' s, residual='+r+
      ', iterations='+api.getLastNiters()+'. Last accepted state retained.');
  }
  return rc;
}

function acceptedSnapshot() {
  return {...readPersistSnapshot(),q:readY(),p:readP(),t:api.getTime(),H:api.getEnergyCurrent()};
}

function makeFrame(rc, includePersistSnapshot = false) {
  const t = api.getTime();
  const g = readGeom();
  const y = readY();
  const {v1,v2}=previousGeometry ? speeds(previousGeometry,g,currentCfg.simDt,currentCfg.params) : {v1:0,v2:0};
  previousGeometry=g;
  const p=readP();
  const energy=includePersistSnapshot ? api.getEnergyCurrent() : null;
  frameCounter += 1;
  return {
    t,
    g,
    y,
    p,
    retryCount,
    v1,
    v2,
    rc,
    libRc: api.getLastLibRc(),
    residual: api.getLastResidual(),
    niters: api.getLastNiters(),
    diag: includePersistSnapshot ? {
      H_cur: energy,
      q_err: api.getQErr(),
      q1_err: api.getQ1Err(),
      q2_err: api.getQ2Err(),
    } : null,
    persistSnapshot: includePersistSnapshot ? {...readPersistSnapshot(),q:y,p,t,H:energy} : null,
  };
}

function scheduleFill(localGen) {
  if (!currentCfg || !generation || filling || halted) return;
  filling = true;
  const pump = () => {
    if (generation !== localGen) return;
    if (halted || !api) { filling=false; return; }
    if (queueCount >= bufferConfig.highWater) { filling = false; return; }
    const budget = Math.min(bufferConfig.chunkSize, bufferConfig.highWater - queueCount);
    const frames = [];
    try {
      for (let i=0;i<budget;i++) frames.push(makeFrame(advance(currentCfg), (frameCounter+1)%15===0));
    } catch (error) {
      halted=true;
      filling=false;
      if (frames.length) post('frames',{generation:localGen,frames});
      post('stopped',{generation:localGen,message:error.message,snapshot:acceptedSnapshot()});
      return;
    }
    queueCount += frames.length;
    if (frames.length) post('frames', {generation:localGen,frames});
    if (queueCount < bufferConfig.highWater && generation === localGen) setTimeout(pump, 0);
    else filling = false;
  };
  setTimeout(pump, 0);
}

self.onmessage = async (ev) => {
  const data = ev.data || {};
  try {
    if (data.type === 'boot') {
      bufferConfig = sanitizeBufferConfig(data.bufferConfig);
      await ensureApi(data.simDt || 1 / 240);
      return;
    }
    await ensureApi();
    if (data.type === 'setRenderLengths') {
      currentRenderLengths = {
        l1Vis: Number(data.l1Vis) || currentRenderLengths.l1Vis,
        l2Vis: Number(data.l2Vis) || currentRenderLengths.l2Vis,
      };
      api.setRenderLengths(currentRenderLengths.l1Vis, currentRenderLengths.l2Vis);
      return;
    }
    if (data.type === 'applyInit') {
      generation += 1;
      queueCount = 0;
      filling = false;
      frameCounter = 0;
      previousGeometry=null;
      retryCount=0;
      halted=false;
      const localGen = generation;
      bufferConfig = sanitizeBufferConfig(data.bufferConfig);
      currentCfg = data.cfg;
      currentRenderLengths = {
        l1Vis: Number(data.l1Vis) || 0.5,
        l2Vis: Number(data.l2Vis) || 1.0,
      };

      configureSolver(currentCfg);
      let rc = api.applyInit();
      if (rc !== 0) throw new Error(`apply_init returned ${rc}`);
      api.setRenderLengths(currentRenderLengths.l1Vis, currentRenderLengths.l2Vis);
      // The renderer uses the analytic potential envelope and initial energy.
      // No preliminary trajectory is needed to initialise the camera.
      const summary={H0:api.getEnergyInitial(),U0:api.getPotentialInitial()};
      if (data.savedState) {
        pushRestoreState(data.savedState);
        rc=api.applyRestore();
        if (rc!==0) throw new Error('apply_restore returned '+rc);
      }
      const initialFrame = makeFrame(0, true);
      const prefillCount = Math.min(Math.max(bufferConfig.lowWater, bufferConfig.chunkSize), bufferConfig.highWater);
      const frames = [];
      let failure='';
      try {
        for (let i=0; i<prefillCount && generation===localGen; i++)
          frames.push(makeFrame(advance(currentCfg),(frameCounter+1)%15===0));
      } catch (error) {
        failure=error.message;
        halted=true;
      }
      queueCount=frames.length;
      post('applied',{ok:true,generation:localGen,simTime:initialFrame.t,summary,initialFrame,frames,failure,
        snapshot:failure ? acceptedSnapshot() : null});
      if (!halted) scheduleFill(localGen);
      return;
    }
    if (data.type === 'drain') {
      // A ready Worker can receive an early drain while the JSON fetch is pending.
      if (!currentCfg || !generation || halted || (data.generation!=null && data.generation!==generation)) return;
      if (data.bufferConfig) bufferConfig = sanitizeBufferConfig(data.bufferConfig);
      queueCount = Math.max(0, queueCount - (Number(data.consumed) || 0));
      if (data.requestFill && queueCount < bufferConfig.highWater) scheduleFill(generation);
      return;
    }
  } catch (err) {
    const message = err && err.message ? err.message : String(err);
    if (data.type === 'applyInit') { halted=true; post('apply_error', { message }); }
    else post('status', { message });
  }
};
