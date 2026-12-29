// Browser loader for the standalone wasm32-wasi reactor. The only WASI import
// is the C runtime's initialization of its stack guard.
var createMcldModule=async function(options = {}) {
  let binary = options.wasmBinary;
  if (!binary) {
    const response = await fetch('./mcld_solver.wasm');
    if (!response.ok) throw new Error('Cannot load the solver WASM: ' + response.status);
    binary = await response.arrayBuffer();
  }
  let wasm;
  const imports = {
    wasi_snapshot_preview1: {
      random_get(ptr, size) {
        if (!globalThis.crypto?.getRandomValues) return 52; // WASI ENOSYS
        globalThis.crypto.getRandomValues(new Uint8Array(wasm.memory.buffer,ptr,size));
        return 0;
      }
    }
  };
  const result = await WebAssembly.instantiate(binary, imports);
  wasm = result.instance.exports;
  wasm._initialize();
  const digits = 2 * wasm.mcld_wallpaper_real_byte_size();
  if (digits !== 32) throw new Error('Expected a 16-byte WebAssembly solver state');
  // The original Worker uses a small cwrap interface. Strings here are only
  // fixed-size hexadecimal representations of one long double each.
  function cwrap(name, type, args) {
    const call = wasm[name];
    if (typeof call !== 'function') throw new Error('Missing WASM export ' + name);
    if (type === 'string') return (...values) => {
      const ptr = call(...values);
      if (!ptr) return '';
      const bytes = new Uint8Array(wasm.memory.buffer,ptr,digits);
      return bytes[0] ? String.fromCharCode(...bytes) : '';
    };
    if (!args.includes('string')) return call;
    return (...values) => {
      let slot = 0;
      for (let i=0;i<args.length;i++) {
        if (args[i] !== 'string') continue;
        const hex = values[i];
        if (typeof hex!=='string' || hex.length!==digits || !/^[0-9a-f]+$/i.test(hex) || slot>=2) return 0;
        const ptr = wasm.mcld_wallpaper_hex_argument(slot++);
        const bytes = new Uint8Array(wasm.memory.buffer,ptr,digits+1);
        for(let k=0;k<digits;k++) bytes[k]=hex.charCodeAt(k);
        bytes[digits]=0;
        values[i]=ptr;
      }
      return call(...values);
    };
  }
  return { cwrap };
};
