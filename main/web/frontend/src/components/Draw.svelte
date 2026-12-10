<script>
  import { onDestroy } from 'svelte';
  import { drawCoordinates } from '../lib/drawCoordinates.js';

  /** @type {WebSocket | null} */ export let socket = null;
  export let connected = false;
  export let owner = false;
  export let mode = 'unknown';
  export let transitioning = false;

  let axis = 1;
  let layer = 0;
  let color = '#ff0000';
  let pixels = Array(64).fill('#000000');
  let loaded = false;
  let sliceLoaded = false;
  let pending = false;
  let status = '';
  let count = 0;
  let editing = -1;
  let dirty = false;
  let playing = false;
  let interval = 500;
  let speedInput = 500;
  /** @type {WebSocket | null} */ let attached = null;

  function refresh() {
    if (attached?.readyState !== WebSocket.OPEN) return;
    attached.send(JSON.stringify({ action: 'draw_get' }));
    refreshSlice();
  }

  function refreshSlice() {
    sliceLoaded = false;
    if (attached?.readyState !== WebSocket.OPEN) return;
    attached.send(JSON.stringify({ action: 'draw_slice', axis, layer }));
  }

  /** @param {MessageEvent} event */
  function onMessage(event) {
    let message;
    try {
      message = JSON.parse(event.data);
    } catch (error) {
      console.error('Invalid Draw WebSocket message:', error);
      status = 'Invalid response from cube.';
      return;
    }
    if (message.event === 'draw_status') {
      if (message.success !== true) {
        loaded = false;
        status = `Unable to load Draw state: ${message.error ?? 'Unknown error'}`;
        return;
      }
      count = message.count;
      editing = message.editing;
      dirty = message.dirty;
      playing = message.playing;
      interval = message.interval_ms;
      speedInput = interval;
      loaded = true;
    } else if (message.event === 'draw_slice') {
      if (message.success !== true) {
        sliceLoaded = false;
        status = `Unable to load layer: ${message.error ?? 'Unknown error'}`;
      } else if (message.axis === axis && message.layer === layer &&
                 typeof message.pixels === 'string' &&
                 /^[0-9a-f]{384}$/i.test(message.pixels)) {
        pixels = Array.from({ length: 64 }, (_, i) =>
          `#${message.pixels.slice(i * 6, i * 6 + 6)}`);
        sliceLoaded = true;
      } else if (message.axis === axis && message.layer === layer) {
        sliceLoaded = false;
        status = 'Invalid layer data from cube.';
      }
    } else if (message.event === 'draw_result') {
      pending = false;
      status = message.success === true ? '' : `Draw command failed: ${message.error ?? 'Unknown error'}`;
      refresh();
      attached?.send(JSON.stringify({ action: 'get_mode' }));
    }
  }

  function onClose() {
    loaded = false;
    sliceLoaded = false;
    pending = false;
    status = 'Disconnected from cube.';
  }

  /** @param {WebSocket | null} next */
  function attach(next) {
    if (attached === next) return;
    if (attached) {
      attached.removeEventListener('open', refresh);
      attached.removeEventListener('message', onMessage);
      attached.removeEventListener('close', onClose);
    }
    attached = next;
    loaded = false;
    sliceLoaded = false;
    if (attached) {
      attached.addEventListener('open', refresh);
      attached.addEventListener('message', onMessage);
      attached.addEventListener('close', onClose);
      refresh();
    }
  }
  $: attach(socket);
  $: if (owner && connected) refresh();
  onDestroy(() => attach(null));

  /** @param {string} action @param {Record<string, unknown>} [params] */
  function send(action, params = {}) {
    if (!attached || attached.readyState !== WebSocket.OPEN || !owner ||
        transitioning || pending) return;
    pending = true;
    status = '';
    attached.send(JSON.stringify({ action, ...params }));
  }

  /** @param {number} index */
  function drawPixel(index) {
    if (!sliceLoaded || playing || mode !== 'draw') return;
    send('draw_pixel', {
      ...drawCoordinates(axis, layer, index),
      color: {
        r: parseInt(color.slice(1, 3), 16),
        g: parseInt(color.slice(3, 5), 16),
        b: parseInt(color.slice(5, 7), 16)
      }
    });
  }

  /** @param {string} action @param {Record<string, unknown>} [params] */
  function discardAndSend(action, params = {}) {
    if (dirty && !window.confirm('Discard unsaved changes to the current frame?')) return;
    send(action, params);
  }

  function setPlayback(nextPlaying) {
    if (!nextPlaying) {
      send('draw_play', { playing: 0, interval_ms: interval });
      return;
    }
    const value = Number(speedInput);
    if (!Number.isInteger(value) || value < 50 || value > 10000) {
      status = 'Frame duration must be an integer from 50 to 10000 ms.';
      return;
    }
    send('draw_play', { playing: nextPlaying ? 1 : 0, interval_ms: value });
  }
</script>

<button type="button"
  onclick={() => send(mode === 'draw' ? 'draw_deactivate' : 'draw_activate')}
  disabled={!connected || !owner || !loaded || pending || transitioning || mode === 'unknown'}
  class="mt-6 w-full rounded-lg bg-blue-600 px-4 py-3 font-semibold text-white disabled:opacity-50">
  {mode === 'draw' ? 'Deactivate Draw' : 'Activate Draw'}
</button>
<p class="mt-4 text-sm text-slate-400">
  Frames are stored on the cube until it restarts. Colors are limited by the cube's brightness cap;
  select black to erase. During playback the grid shows the draft.
</p>
<div class="mt-4 grid grid-cols-2 gap-3">
  <label class="text-sm text-slate-300">View
    <select value={axis} onchange={(event) => { axis = Number(event.currentTarget.value); refreshSlice(); }}
      class="mt-1 w-full rounded bg-slate-800 p-2 text-white">
      <option value={0}>X: right side</option>
      <option value={1}>Y: front</option>
      <option value={2}>Z: top</option>
    </select>
  </label>
  <label class="text-sm text-slate-300">Layer
    <select value={layer} onchange={(event) => { layer = Number(event.currentTarget.value); refreshSlice(); }}
      class="mt-1 w-full rounded bg-slate-800 p-2 text-white">
      {#each Array.from({ length: 8 }, (_, i) => i) as i}<option value={i}>{i}</option>{/each}
    </select>
  </label>
</div>
<p class="mt-2 text-xs text-slate-400">
  {axis === 0 ? 'Left to right: front to back; top to bottom: top to bottom.' :
    axis === 1 ? 'Left to right: left to right; top to bottom: top to bottom.' :
    'Left to right: left to right; top to bottom: back to front.'}
</p>
<label class="mt-4 flex items-center gap-3 text-sm text-slate-300">
  Draw color <input type="color" bind:value={color} class="h-10 w-16" />
</label>
<div class="mt-3 grid grid-cols-8 gap-1" role="group" aria-label="Draw pixels">
  {#each pixels as pixel, index}
    <button type="button" aria-label={`Row ${Math.floor(index / 8) + 1}, column ${index % 8 + 1}`}
      title={`Row ${Math.floor(index / 8) + 1}, column ${index % 8 + 1}`}
      style={`background-color: ${pixel}`}
      onclick={() => drawPixel(index)}
      disabled={!connected || !owner || !loaded || !sliceLoaded || pending ||
        transitioning || mode !== 'draw' || playing}
      class="aspect-square rounded border border-slate-500 disabled:cursor-not-allowed"></button>
  {/each}
</div>
<p class="mt-3 text-sm text-slate-300">
  {editing < 0 ? 'New frame' : `Editing frame ${editing + 1}`}{dirty ? ' (unsaved changes)' : ''}
</p>
<div class="mt-3 grid grid-cols-2 gap-2">
  <button type="button" onclick={() => discardAndSend('draw_new')}
    disabled={!connected || !owner || !loaded || pending || transitioning || mode !== 'draw' || playing}
    class="rounded bg-slate-700 px-3 py-2 text-white disabled:opacity-50">New blank frame</button>
  <button type="button" onclick={() => send('draw_save')}
    disabled={!connected || !owner || !loaded || pending || transitioning || mode !== 'draw' || playing || (editing < 0 && count >= 16)}
    class="rounded bg-green-700 px-3 py-2 text-white disabled:opacity-50">
    {editing < 0 ? 'Save frame' : 'Update frame'}
  </button>
</div>
<h3 class="mt-5 font-semibold text-white">Saved frames ({count}/16)</h3>
{#each Array.from({ length: count }, (_, i) => i) as i}
  <div class="mt-2 grid grid-cols-3 items-center gap-2 text-sm text-slate-300">
    <span>Frame {i + 1}</span>
    <button type="button" onclick={() => discardAndSend('draw_load', { index: i })}
      disabled={!connected || !owner || pending || transitioning || mode !== 'draw' || playing}
      class="rounded bg-slate-700 px-2 py-2 text-white disabled:opacity-50">Edit</button>
    <button type="button" onclick={() => { if (window.confirm(`Delete frame ${i + 1}?`)) send('draw_delete', { index: i }); }}
      disabled={!connected || !owner || pending || transitioning || mode !== 'draw' || playing}
      class="rounded bg-red-800 px-2 py-2 text-white disabled:opacity-50">Delete</button>
  </div>
{/each}
<label class="mt-5 block text-sm text-slate-300" for="draw-interval">Frame duration (50–10000 ms)</label>
<input id="draw-interval" type="number" min="50" max="10000" step="1" bind:value={speedInput}
  class="mt-2 w-full rounded bg-slate-800 p-2 text-white" />
<div class="mt-3 grid grid-cols-2 gap-2">
  <button type="button" onclick={() => setPlayback(!playing)}
    disabled={!connected || !owner || !loaded || pending || transitioning || mode !== 'draw' || (!playing && count < 2)}
    class="rounded bg-blue-600 px-3 py-2 text-white disabled:opacity-50">{playing ? 'Stop' : 'Play'}</button>
  <button type="button" onclick={() => setPlayback(true)}
    disabled={!connected || !owner || !loaded || pending || transitioning || mode !== 'draw' || !playing}
    class="rounded bg-slate-700 px-3 py-2 text-white disabled:opacity-50">Update speed</button>
</div>
{#if status}<p role="status" class="mt-3 text-sm text-red-400">{status}</p>{/if}
