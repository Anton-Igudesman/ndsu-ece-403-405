<script>
  import { onMount } from 'svelte';
  import Draw from '../components/Draw.svelte';

  /** @typedef {'Blink' | 'Fade' | 'Pockets' | 'Text' | 'Audio EQ' | 'Analog Pulse' | "Rubik's Cube" | 'Draw'} EffectTab */

  /** @type {EffectTab} */
  let activeTab = 'Blink';

  /** @type {EffectTab[]} */
  const effects = ['Blink', 'Fade', 'Pockets', 'Text', 'Audio EQ', 'Analog Pulse', "Rubik's Cube", 'Draw'];

  let rubikSize = 3;
  let rubikLoaded = false;
  let rubikPending = false;
  let rubikStatus = '';
  let pocketsStatus = '';

  // Effects Dashboard WebSocket connection and ownership state
  /** @type {WebSocket | null} */
  let effectsSocket = null;

  let effectsConnected = false;
  let isEffectsOwner = false;
  let effectsOwnerPresent = false;
  let isEffectsAdmin = false;

  // Track whether this client has requested LED control
  let effectsControlPending = false;

  // Feedback from controller ownership operations
  let effectsControlStatus = '';

  // Current LED operating mode reported by the ESP32
  let activeLedMode = 'unknown';

  // Track whether the ESP32 is transitioning between LED modes
  let effectsTransitioning = false;

  // Feedback from ESP32 after saving a layer
  let blinkSaveStatus = '';

  // Track whether a Blink configuration save is awaiting acknowledgment
  let blinkSavePending = false;

  // Identify the layer awaiting a Save acknowledgment
  /** @type {number | null} */
  let blinkPendingLayer = null;

  // Prevent overlapping Blink mode requests
  let blinkModePending = false;

  // Track Pockets mode requests and feedback
  let pocketsModePending = false;

  // Track which Blink layers have loaded their configurations from the ESP32
  /** @type {boolean[]} */
  let blinkLayersLoaded = Array(8).fill(false);

  // Animation style values match the firmware enumeration
  const TEXT_STYLE_STANDARD = 0;
  const TEXT_STYLE_WEAVE = 1;
  const TEXT_STYLE_MOVING_FACE = 2;

  let textAnimationStyle = TEXT_STYLE_STANDARD;

  // Current text configuration loaded from ESP32
  let textMessage = '';
  let textDefaultColor = '#000065';
  let textCharacterColors = Array(12).fill('#000065');
  let textScrollInterval = 150;

  // Track firmware configuration and command acknowledgments
  let textConfigLoaded = false;
  let textSavePending = false;
  let textModePending = false;
  let textStatus = '';

  // Vertical weaving pattern values match the firmware enumeration
  const TEXT_WEAVE_SINE = 0;
  const TEXT_WEAVE_ZIGZAG = 1;
  const TEXT_WEAVE_ALTERNATING = 2;
  const TEXT_WEAVE_STAIRCASE = 3;
  const TEXT_WEAVE_CUSTOM = 4;

  // Vertical weaving configuration
  let textWeaveConfig = {
    pattern: TEXT_WEAVE_SINE,
    amplitude: 3,
    wavelength: 6,
    interval_ms: 150,
    allow_clipping: true,
    custom_pattern: [0, 1, 3, 1, 0, -1, -3, -1]
  };

  // Editable comma-separated custom pattern
  let textCustomPatternInput = '0, 1, 3, 1, 0, -1, -3, -1';

  // Depth movement values match the firmware enumeration
  const TEXT_DEPTH_FIXED = 0;
  const TEXT_DEPTH_BOUNCE = 1;

  // Moving face depth configuration
  let textDepthConfig = {
    mode: TEXT_DEPTH_BOUNCE,
    fixed_depth: 0,
    min_depth: 0,
    max_depth: 7,
    interval_ms: 150
  };

  // Audio EQ configuration
  let eqConfigLoaded = false;
  let eqSavePending = false;
  let eqStatus = '';

  let eqLowLevels = 3;
  let eqMidLevels = 3;
  let eqHighLevels = 2;

  let eqLowColor = '#00ff00';
  let eqMidColor = '#ffff00';
  let eqHighColor = '#ff0000';
  let eqModePending = false;

  // Track digital audio calibration requests
  let eqCalibrationPending = false;
  let eqCalibrationStatus = '';

  // Analog Pulse configuration
  let analogConfigLoaded = false;
  let analogSavePending = false;
  let analogModePending = false;
  let analogStatus = '';

  let analogLowLevels = 4;
  let analogMidLevels = 0;
  let analogHighLevels = 4;

  let analogLowColor = '#00ff00';
  let analogMidColor = '#ffff00';
  let analogHighColor = '#ff0000';

  // Connect to the ESP32's existing terminal WebSocket
  function connectEffectsSocket() {
    // Determine whether this device can take control as an administrator
    async function refreshEffectsAdminStatus() {
      try {
        const response = await fetch('/api/controller/status', {
          cache: 'no-store'
        });

        if (!response.ok) {
          isEffectsAdmin = false;
          return;
        }

        const data = await response.json();
        isEffectsAdmin = data.auth_state === 3;
      } catch (error) {
        console.error('Unable to retrieve Effects administrator status:', error);
        isEffectsAdmin = false;
      }
    }
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const url = `${protocol}//${window.location.host}/ws/terminal`;

    effectsSocket = new WebSocket(url);

    effectsSocket.onopen = () => {
      // Require fresh configuration readback for this connection
      refreshEffectsAdminStatus();
      blinkLayersLoaded = Array(8).fill(false);
      effectsConnected = true;

      // Retrieve current controller mode and ownership status
      effectsSocket?.send(JSON.stringify({ action: 'get_mode' }));
      effectsSocket?.send(JSON.stringify({ action: 'get_ownership' }));
      effectsSocket?.send(JSON.stringify({ action: 'rubik_get' }));

      // Retrieve the saved configuration for all eight physical layers
      for (const layer of blinkLayers) {
        effectsSocket?.send(JSON.stringify({
          action: 'blink_get_layer',
          layer
        }));
      }

      // Retrieve the saved Fade configuration for all eight physical layers
      for (const layer of blinkLayers) {
        effectsSocket?.send(JSON.stringify({
          action: 'fade_get_layer',
          layer
        }));
      }

      // Retrieve saved scrolling text configuration
      textConfigLoaded = false;
      effectsSocket?.send(JSON.stringify({ action: 'text_get_config' }));

      // Retrieve saved Audio EQ configuration
      eqConfigLoaded = false;
      effectsSocket?.send(JSON.stringify({ action: 'eq_get_config' }));

      // Retrieve saved Analog Pulse configuration
      analogConfigLoaded = false;
      effectsSocket?.send(JSON.stringify({ action: 'analog_get_config' }));
    };

    // Process controller mode and ownership updates
    effectsSocket.onmessage = (event) => {
      try {
        const message = JSON.parse(event.data);

        if (message.event === 'terminal_ownership_changed' ||
            message.event === 'terminal_ownership_status_result') {
              isEffectsOwner = message.is_owner === true;
              effectsOwnerPresent = message.owner_present === true;
              effectsControlPending = message.request_pending === true;
            }

        // Handle control request and release acknowledgments
        if (message.event === 'control_request_result' ||
            message.event === 'control_release_result' ||
            message.event === 'control_takeover_result') {
          if (message.success !== true) {
            console.error('LED control operation failed:', message.error);
            effectsControlStatus = `Control operation failed: ${message.error ?? 'Unknown error'}`;
          } else effectsControlStatus = '';

          // Refresh ownership state after the operation
          effectsSocket?.send(JSON.stringify({ action: 'get_ownership' }));
        }

        // Track the active LED mode and ongoing transitions
        if (message.event === 'mode_status' && message.success === true) {
          activeLedMode = message.mode;
          effectsTransitioning = message.transitioning === true;
          if (!effectsTransitioning) blinkModePending = false;
        }

        if (message.event === 'rubik_config') {
          if (message.success === true) {
            rubikSize = message.size;
            rubikLoaded = true;
          } else rubikStatus = `Unable to load cube: ${message.error ?? 'Unknown error'}`;
        }

        if (message.event === 'rubik_result') {
          rubikPending = false;
          rubikStatus = message.success === true ? '' : `Cube command failed: ${message.error ?? 'Unknown error'}`;
          effectsSocket?.send(JSON.stringify({ action: 'rubik_get' }));
          effectsSocket?.send(JSON.stringify({ action: 'get_mode' }));
        }

        // Process Blink activation and deactivation acknowledgments
        if (message.event === 'blink_activation_result' ||
            message.event === 'blink_deactivation_result') {
          if (message.success !== true) {
            blinkModePending = false;
            console.error('Blink mode change failed:', message.error);
          }

          // Refresh controller state after the request
          effectsSocket?.send(JSON.stringify({ action: 'get_mode' }));
        }

        // Process the ESP32's Blink configuration save result
        if (message.event === 'blink_save_result') {
          const savedLayer = blinkPendingLayer;
          blinkSavePending = false;
          blinkPendingLayer = null;

          if (message.success === true && message.layer === savedLayer) {
            blinkSaveStatus = `Layer ${savedLayer} settings saved successfully`;
          } else {
            blinkSaveStatus = `Save failed: ${message.error ?? 'Unexpected layer acknowledgment'}`;
            console.error('Blink save failed:', message);
          }
        }

        // Process the ESP32's Fade configuration save result
        if (message.event === 'fade_save_result') {
          const savedLayer = fadePendingLayer;

          fadeSavePending = false;
          fadePendingLayer = null;

          if (message.success === true && message.layer === savedLayer) {
            fadeSaveStatus = `Layer ${savedLayer} settings saved successfully`;
          } else {
            fadeSaveStatus = `Save failed: ${message.error ?? 'Unexpected layer acknowledgment'}`;
            console.error('Fade save failed:', message);
          }
        }

        // Process Fade activation and deactivation acknowledgments
        if (message.event === 'fade_activation_result' ||
            message.event === 'fade_deactivation_result') {
          if (message.success !== true) {
            console.error('Fade mode change failed:', message.error);
          }

          // Refresh the controller's actual operating mode
          effectsSocket?.send(JSON.stringify({ action: 'get_mode' }));
        }

        // Process Pockets activation and deactivation acknowledgments
        if (message.event === 'pockets_activation_result' ||
            message.event === 'pockets_deactivation_result') {
          pocketsModePending = false;

          if (message.success !== true) {
            pocketsStatus = `Pockets mode change failed: ${message.error ?? 'Unknown error'}`;
          } else {
            pocketsStatus = '';
          }

          // Refresh the controller's actual operating mode
          effectsSocket?.send(JSON.stringify({ action: 'get_mode' }));
        }

        // Process Audio EQ activation and deactivation acknowledgments
        if (message.event === 'eq_activation_result' ||
            message.event === 'eq_deactivation_result') {
          eqModePending = false;

          if (message.success !== true) {
            eqStatus = `Audio EQ mode change failed: ${message.error ?? 'Unknown error'}`;
          } else {
            eqStatus = '';
          }

          // Refresh the controller's actual operating mode
          effectsSocket?.send(JSON.stringify({ action: 'get_mode' }));
        }

        // Process Analog Pulse activation and deactivation acknowledgments
        if (message.event === 'analog_activation_result' ||
            message.event === 'analog_deactivation_result') {
          analogModePending = false;

          if (message.success !== true) {
            analogStatus = `Analog Pulse mode change failed: ${message.error ?? 'Unknown error'}`;
          } else {
            analogStatus = '';
          }

          // Refresh the controller's actual operating mode
          effectsSocket?.send(JSON.stringify({ action: 'get_mode' }));
        }

        // Process Text activation and deactivation acknowledgments
        if (message.event === 'text_activation_result' ||
            message.event === 'text_deactivation_result') {
          textModePending = false;

          if (message.success !== true) {
            textStatus = `Text mode change failed: ${message.error ?? 'Unknown error'}`;
          } else {
            textStatus = '';
          }

          // Refresh the controller's actual operating mode
          effectsSocket?.send(JSON.stringify({ action: 'get_mode' }));
        }

        // Handle scrolling text configuration command results
        if ([
          'text_message_result',
          'text_default_color_result',
          'text_character_color_result',
          'text_reset_colors_result',
          'text_scroll_interval_result',
          'text_reset_config_result',
          'text_style_result',
          'text_weave_config_result',
          'text_depth_config_result'
        ].includes(message.event)) {
          textSavePending = false;

          if (message.success !== true) {
            textStatus = `Text update failed: ${message.error ?? 'Unknown error'}`;
          } else {
            textStatus = 'Text settings updated successfully';

            // Read back the configuration confirmed by the ESP32
            effectsSocket?.send(JSON.stringify({ action: 'text_get_config' }));
          }
        }

        // Process Audio EQ configuration save result
        if (message.event === 'eq_save_result') {
          eqSavePending = false;
          console.log('EQ save response:', message);

          if (message.success !== true) {
            eqStatus = `Audio EQ update failed: ${message.error ?? 'Unknown error'}`;
          } else {
            eqStatus = 'Audio EQ settings updated successfully';

            // Read back the configuration confirmed by the ESP32
            effectsSocket?.send(JSON.stringify({ action: 'eq_get_config' }));
          }
        }
        
        // Process Analog Pulse configuration save result
        if (message.event === 'analog_save_result') {
          analogSavePending = false;

          if (message.success !== true) {
            analogStatus = `Analog Pulse update failed: ${message.error ?? 'Unknown error'}`;
          } else {
            analogStatus = 'Analog Pulse settings updated successfully';

            // Read back the configuration confirmed by the ESP32
            effectsSocket?.send(JSON.stringify({ action: 'analog_get_config' }));
          }
        }

        // Process digital audio calibration acknowledgment
        if (message.event === 'eq_calibration_result') {
          eqCalibrationPending = false;

          if (message.success === true) eqCalibrationStatus = 'Calibration requested. Keep the environment quiet';
          else eqCalibrationStatus = `Calibration request failed: ${message.error ?? 'Unknown error'}`;
        }

        // Load saved Fade configurations returned by the ESP32
        if (message.event === 'fade_layer_config' && message.success === true) {
          const layer = message.layer;

          if (Number.isInteger(layer) && layer >= 0 && layer < fadeConfigs.length) {
            fadeConfigs[layer] = {
              colors: [
                rgbToHex(message.color1),
                rgbToHex(message.color2),
                rgbToHex(message.color3)
              ],
              colorCount: message.color_count,
              brightness: message.brightness,
              transitionSteps: message.transition_steps
            };

            // Notify Svelte that the selected layer configuration changed
            fadeConfigs = [...fadeConfigs];
          }
        }

        // Load saved Blink configurations returned by the ESP32
        if (message.event === 'blink_layer_config' && message.success === true) {
          const layer = message.layer;

          if (Number.isInteger(layer) && layer >= 0 && layer < blinkConfigs.length) {
            blinkConfigs[layer] = {
              red: message.r,
              green: message.g,
              blue: message.b,
              brightness: message.brightness,
              interval: message.interval_ms
            };

            // Mark this layer ready after receiving its firmware configuration
            blinkLayersLoaded[layer] = true;
            blinkLayersLoaded = [...blinkLayersLoaded];

            // Update sliders only if this is the selected layer
            if (layer === activeBlinkLayer) {
              blinkRed = message.r;
              blinkGreen = message.g;
              blinkBlue = message.b;
              blinkBrightness = message.brightness;
              blinkInterval = message.interval_ms;
            }
          }
        }

        // Load scrolling text settings returned by the ESP32
        if (message.event === 'text_config' && message.success === true) {
          textMessage = message.message;
          textDefaultColor = rgbToHex(message.default_color);
          textCharacterColors = message.character_colors.map(rgbToHex);
          textScrollInterval = message.interval_ms;

          // Load selected animation style
          textAnimationStyle = message.style;

          // Load vertical weaving configuration
          textWeaveConfig = message.weave;
          textCustomPatternInput = textWeaveConfig.custom_pattern.join(', ');
          textDepthConfig = message.depth;

          textConfigLoaded = true;
        }

        // Load Audio EQ settings returned by the ESP32
        if (message.event === 'eq_config' && 
            message.success === true &&
            Number.isInteger(message.low_levels) &&
            Number.isInteger(message.mid_levels) &&
            Number.isInteger(message.high_levels) &&
            message.low_color &&
            message.mid_color &&
            message.high_color) {
              eqLowLevels = message.low_levels;
              eqMidLevels = message.mid_levels;
              eqHighLevels = message.high_levels;

              eqLowColor = rgbToHex(message.low_color);
              eqMidColor = rgbToHex(message.mid_color);
              eqHighColor = rgbToHex(message.high_color);

              eqConfigLoaded = true;
        }

        // Load Analog Pulse settings returned by the ESP32
        if (message.event === 'analog_config' &&
            message.success === true &&
            Number.isInteger(message.low_levels) &&
            Number.isInteger(message.mid_levels) &&
            Number.isInteger(message.high_levels) &&
            message.low_color &&
            message.mid_color &&
            message.high_color) {
              analogLowLevels = message.low_levels;
              analogMidLevels = message.mid_levels;
              analogHighLevels = message.high_levels;

              analogLowColor = rgbToHex(message.low_color);
              analogMidColor = rgbToHex(message.mid_color);
              analogHighColor = rgbToHex(message.high_color);

              analogConfigLoaded = true;
        }
      } catch (error) {
        console.error('Invalid Effects WebSocket message:', error);
      }
    };

    effectsSocket.onclose = () => {
      effectsConnected = false;
      isEffectsOwner = false;
      effectsOwnerPresent = false;
      effectsControlPending = false;
      effectsTransitioning = false;
      rubikLoaded = false;
      rubikPending = false;
      activeLedMode = 'unknown';

      // Discard pending operations and stale firmware configuration state
      blinkSavePending = false;
      blinkPendingLayer = null;
      blinkModePending = false;
      blinkLayersLoaded = Array(8).fill(false);
      blinkSaveStatus = '';
      fadeSavePending = false;
      fadePendingLayer = null;
      fadeSaveStatus = '';
      pocketsModePending = false;
      pocketsStatus = '';
      effectsControlStatus = '';

      // Discard pending Text operations and require fresh configuration
      textConfigLoaded = false;
      textSavePending = false;
      textModePending = false;
      textStatus = '';

      // Discard pending Audio EQ operations and require fresh configuration
      eqConfigLoaded = false;
      eqSavePending = false;
      eqStatus = '';
      eqModePending = false;
      eqCalibrationPending = false;
      eqCalibrationStatus = '';

      // Discard pending Analog Pulse operations and require fresh configuration
      analogConfigLoaded = false;
      analogSavePending = false;
      analogModePending = false;
      analogStatus = '';
    };
  }

  // Open the Effects WebSocket when the page loads and close it when leaving
  onMount(() => {
    connectEffectsSocket();

    // Keep the dashboard synchronized with ESP32 mode changes
    const modePoll = window.setInterval(() => {
      if (effectsSocket?.readyState === WebSocket.OPEN) {
        effectsSocket.send(JSON.stringify({ action: 'get_mode' }));
      }
    }, 500);

    return () => {
      window.clearInterval(modePoll);
      effectsSocket?.close();
      effectsSocket = null;
    };
  });

  // Physical LED cube layer currently being configured
  let activeBlinkLayer = 0;

  // Available physical layers (Z = 0 through 7)
  const blinkLayers = Array.from({ length: 8 }, (_, index) => index);

  /**
   * Configuration for one physical Blink layer.
   * @typedef {Object} BlinkLayerConfig
   * @property {number} red - RGB red channel (0-255)
   * @property {number} green - RGB green channel (0-255)
   * @property {number} blue - RGB blue channel (0-255)
   * @property {number} brightness - Brightness percentage (0-100)
   * @property {number} interval - ON/OFF duration in milliseconds
   */

  /**
   * Configuration for one physical Fade layer.
   * @typedef {Object} FadeLayerConfig
   * @property {string[]} colors - Three RGB colors stored as hexadecimal strings
   * @property {number} colorCount - Number of active colors (2 or 3)
   * @property {number} brightness - Brightness percentage (0-100)
   * @property {number} transitionSteps - Number of interpolation steps per color
   */

  // Independent settings for each physical Blink layer
  /** @type {BlinkLayerConfig[]} */
  let blinkConfigs = Array.from({ length: 8 }, () => ({
    red: 255,
    green: 0,
    blue: 0,
    brightness: 100,
    interval: 500
  }));

  // Independent Fade settings for all eight physical layers
  /** @type {FadeLayerConfig[]} */
  let fadeConfigs = Array.from({ length: 8 }, () => ({
    colors: ['#ff0000', '#00ff00', '#0000ff'],
    colorCount: 3,
    brightness: 100,
    transitionSteps: 200
  }));

  // Physical Fade layer currently being configured
  let activeFadeLayer = 0;

  // Track Fade configuration saves and their acknowledgments
  let fadeSavePending = false;

  /** @type {number | null} */
  let fadePendingLayer = null;

  let fadeSaveStatus = '';
  
  // Load the selected layer's configuration into the sliders
  /** @param {number} layer */
  function selectBlinkLayer(layer) {

    const config = blinkConfigs[layer];

    if (!config) return;

    // Preserve the current layer's edits before switching
    blinkConfigs[activeBlinkLayer] = {
      red: blinkRed,
      green: blinkGreen,
      blue: blinkBlue,
      brightness: blinkBrightness,
      interval: blinkInterval
    };

    activeBlinkLayer = layer;
    blinkRed = config.red;
    blinkGreen = config.green;
    blinkBlue = config.blue;
    blinkBrightness = config.brightness;
    blinkInterval = config.interval;
  }

  // Capture the selected layer's current slider settings
  function getCurrentBlinkConfig() {
    return {
      red: blinkRed,
      green: blinkGreen,
      blue: blinkBlue,
      brightness: blinkBrightness,
      interval: blinkInterval
    };
  }

  // Send the selected Blink layer configuration to the ESP32
  function saveBlinkLayer() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner)
      return;

    // Prevent another Save while awaiting the ESP32's response
    if (blinkSavePending)
      return;

    const config = getCurrentBlinkConfig();

    // Mark the Save operation as pending before transmitting
    blinkSavePending = true;
    blinkPendingLayer = activeBlinkLayer;
    blinkSaveStatus = '';

    effectsSocket.send(JSON.stringify({
      action: 'blink_save_layer',
      layer: activeBlinkLayer,
      r: config.red,
      g: config.green,
      b: config.blue,
      brightness: config.brightness,
      interval_ms: config.interval
    }));
  }

  /**
   * Convert a hexadecimal color into RGB channels.
   * @param {string} hex
   * @returns {{ r: number, g: number, b: number }}
   */
  function hexToRgb(hex) {
    return {
      r: parseInt(hex.slice(1, 3), 16),
      g: parseInt(hex.slice(3, 5), 16),
      b: parseInt(hex.slice(5, 7), 16)
    };
  }

  /**
   * Convert RGB channels from the ESP32 into a color-picker value.
   * @param {{ r: number, g: number, b: number }} color
   * @returns {string}
   */
  function rgbToHex(color) {
    return '#' + [color.r, color.g, color.b]
      .map(channel => channel.toString(16).padStart(2, '0'))
      .join('');
  }

  // Save the selected Fade layer configuration to the ESP32
  function saveFadeLayer() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner || fadeSavePending)
      return;

    const config = fadeConfigs[activeFadeLayer];
    if (!config) return;

    // Convert all three colors, including an inactive third color
    const colors = config.colors.map(hexToRgb);

    fadeSavePending = true;
    fadePendingLayer = activeFadeLayer;
    fadeSaveStatus = '';

    effectsSocket.send(JSON.stringify({
      action: 'fade_save_layer',
      layer: activeFadeLayer,
      color_count: config.colorCount,
      color1: colors[0],
      color2: colors[1],
      color3: colors[2],
      brightness: config.brightness,
      transition_steps: config.transitionSteps
    }));
  }

  // Save the Audio EQ zone configuration to the ESP32
  function saveEqConfig() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner || !eqConfigLoaded || eqSavePending)
      return;

    if (eqLowLevels + eqMidLevels + eqHighLevels !== 8) {
      eqStatus = 'LED allocations must total 8';
      return;
    }

    eqSavePending = true;
    eqStatus = '';

    effectsSocket.send(JSON.stringify({
      action: 'eq_save_config',
      low_levels: eqLowLevels,
      mid_levels: eqMidLevels,
      high_levels: eqHighLevels,
      low_color: hexToRgb(eqLowColor),
      mid_color: hexToRgb(eqMidColor),
      high_color: hexToRgb(eqHighColor)
    }));
  }

  // Save the Analog Pulse configuration to the ESP32
  function saveAnalogConfig() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner || !analogConfigLoaded || analogSavePending)
      return;

    if (analogLowLevels + analogMidLevels + analogHighLevels !== 8) {
      analogStatus = 'Layer allocations must total 8';
      return;
    }

    analogSavePending = true;
    analogStatus = '';

    effectsSocket.send(JSON.stringify({
      action: 'analog_save_config',
      low_levels: analogLowLevels,
      mid_levels: analogMidLevels,
      high_levels: analogHighLevels,
      low_color: hexToRgb(analogLowColor),
      mid_color: hexToRgb(analogMidColor),
      high_color: hexToRgb(analogHighColor)
    }));
  }

  // Activate or deactivate Blink based on the ESP32's reported mode
  function toggleBlink() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner || effectsTransitioning || blinkModePending)
      return;

    const action = activeLedMode === 'blink'
      ? 'blink_deactivate'
      : 'blink_activate';

    blinkModePending = true;

    effectsSocket.send(JSON.stringify({ action }));
  }

  // Activate or deactivate Fade using the existing LED controller
  function toggleFade() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner || effectsTransitioning)
      return;

    const action = activeLedMode === 'fade'
      ? 'fade_deactivate'
      : 'fade_activate';

    effectsSocket.send(JSON.stringify({ action }));
  }

  // Activate or deactivate Pockets through the existing LED controller
  function togglePockets() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner || effectsTransitioning ||
        pocketsModePending || activeLedMode === 'unknown')
      return;

    const action = activeLedMode === 'pockets'
      ? 'pockets_deactivate'
      : 'pockets_activate';

    pocketsModePending = true;
    pocketsStatus = '';

    effectsSocket.send(JSON.stringify({ action }));
  }

  /** @param {string} action @param {Record<string, number>} [params] */
  function sendRubik(action, params = {}) {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN ||
        !isEffectsOwner || rubikPending || effectsTransitioning) return;

    rubikPending = true;
    rubikStatus = '';
    effectsSocket.send(JSON.stringify({ action, ...params }));
  }

  /**
   * Send one Text configuration command to the ESP32.
   * @param {string} action
   * @param {Record<string, unknown>} [params]
   */
  function sendTextCommand(action, params = {}) {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN) return;
    if (!isEffectsOwner || !textConfigLoaded || textSavePending) return;

    textSavePending = true;
    textStatus = '';

    effectsSocket.send(JSON.stringify({ action, ...params }));
  }

  // Save the scrolling message
  function saveTextMessage() {
    sendTextCommand('text_set_message', { message: textMessage });
  }

  // Save the default RGB color
  function saveTextDefaultColor() {
    sendTextCommand('text_set_default_color', {
      color: hexToRgb(textDefaultColor)
    });
  }

  // Save one character's RGB color
  /** @param {number} index */
  function saveTextCharacterColor(index) {
    sendTextCommand('text_set_character_color', {
      index,
      color: hexToRgb(textCharacterColors[index])
    });
  }

  // Save the scrolling interval
  function saveTextScrollInterval() {
    sendTextCommand('text_set_scroll_interval', {
      interval_ms: textScrollInterval
    });
  }

  // Save the selected text animation style
  function saveTextAnimationStyle() {
    sendTextCommand('text_set_style', {
      style: textAnimationStyle
    });
  }

  // Save the complete vertical weaving configuration
  function saveTextWeaveConfig() {
    const entries = textCustomPatternInput.split(',')
      .map(value => value.trim());

    const offsets = entries.map(Number);

    // Validate custom pattern length and signed integer offsets
    if (entries.length < 1 || entries.length > 12 ||
        entries.some(value => !/^-?\d+$/.test(value)) ||
        offsets.some(value => !Number.isInteger(value) ||
                              value < -5 || value > 5)) {
      textStatus = 'Enter 1-12 integer offsets between -5 and 5';
      return;
    }

    sendTextCommand('text_set_weave_config', {
      ...textWeaveConfig,
      custom_pattern: offsets
    });
  }

  // Save the complete moving face depth configuration
  function saveTextDepthConfig() {
    if (textDepthConfig.min_depth >= textDepthConfig.max_depth) {
      textStatus = 'Minimum depth must be less than maximum depth';
      return;
    }

    sendTextCommand('text_set_depth_config', {
      ...textDepthConfig
    });
  }

  // Restore character colors to their defaults
  function resetTextColors() {
    sendTextCommand('text_reset_colors');
  }

  // Restore the complete text configuration
  function resetTextConfig() {
    sendTextCommand('text_reset_config');
  }

  // Activate or deactivate Text through the existing LED controller
  function toggleText() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN) return;
    if (!isEffectsOwner || !textConfigLoaded ||
        effectsTransitioning || textModePending) return;

    const action = activeLedMode === 'text'
      ? 'text_deactivate'
      : 'text_activate';

    textModePending = true;
    textStatus = '';

    effectsSocket.send(JSON.stringify({ action }));
  }

  // Activate or deactivate Audio EQ through the existing LED controller
  function toggleEq() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner || !eqConfigLoaded ||
        effectsTransitioning || eqModePending)
      return;

    const action = activeLedMode === 'audio_eq'
      ? 'eq_deactivate'
      : 'eq_activate';

    eqModePending = true;
    eqStatus = '';

    effectsSocket.send(JSON.stringify({ action }));
  }

  // Activate or deactivate Analog Pulse through the LED controller
  function toggleAnalog() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner || !analogConfigLoaded ||
        effectsTransitioning || analogModePending)
      return;

    const action = activeLedMode === 'analog_pulse'
      ? 'analog_deactivate'
      : 'analog_activate';

    analogModePending = true;
    analogStatus = '';

    effectsSocket.send(JSON.stringify({ action }));
  }

  // Request digital microphone noise floor calibration
  function calibrateDigitalAudio() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (!isEffectsOwner || eqCalibrationPending)
      return;

    eqCalibrationPending = true;
    eqCalibrationStatus = '';

    effectsSocket.send(JSON.stringify({
      action: 'eq_calibrate'
    }));
  }

  // Request or release LED control through the existing Terminal WebSocket
  function toggleEffectsControl() {
    if (!effectsSocket || effectsSocket.readyState !== WebSocket.OPEN)
      return;

    if (effectsControlPending)
      return;

    const action = isEffectsOwner
      ? 'release_control'
      : isEffectsAdmin
        ? 'admin_takeover'
        : 'request_control';

    effectsSocket.send(JSON.stringify({ action }));
  }

  // Blink RGB color ratios
  let blinkRed = 255;
  let blinkGreen = 0;
  let blinkBlue = 0;

  // Brightness percentage and on/off interval
  let blinkBrightness = 100;
  let blinkInterval = 500;

  // Calculated RGB values sent to the LED driver
  let blinkOutputRed = 0;
  let blinkOutputGreen = 0;
  let blinkOutputBlue = 0;

  // Scale RGB ratios using the firmware's configured brightness limit
  $: blinkOutputRed = Math.round(
    (blinkRed / 255) * (blinkBrightness / 100) * __LED_MAX_BRIGHTNESS__
  );

  $: blinkOutputGreen = Math.round(
    (blinkGreen / 255) * (blinkBrightness / 100) * __LED_MAX_BRIGHTNESS__
  );

  $: blinkOutputBlue = Math.round(
    (blinkBlue / 255) * (blinkBrightness / 100) * __LED_MAX_BRIGHTNESS__
  );

  // Browser preview uses the full RGB range
  $: blinkPreviewRed = Math.round(blinkRed * blinkBrightness / 100);
  $: blinkPreviewGreen = Math.round(blinkGreen * blinkBrightness / 100);
  $: blinkPreviewBlue = Math.round(blinkBlue * blinkBrightness / 100);

</script>
<main class="min-h-screen flex items-center justify-center bg-slate-950 px-4">
  <div class="w-full max-w-md text-center">
    <h1 class="text-5xl font-bold text-white">LED Effects</h1>
    <p class="mt-4 text-lg text-slate-400">
      Select and configure LED cube effects.
    </p>
    
    <!-- Request or release control of the LED cube -->
    <button
      type="button"
      onclick={toggleEffectsControl}
      disabled={!effectsConnected || effectsControlPending}
      class="mt-6 w-full rounded-lg bg-slate-700 px-6 py-3 font-semibold text-white hover:bg-slate-600 disabled:cursor-not-allowed disabled:opacity-50"
    >
      {isEffectsOwner
        ? 'Release Control'
        : effectsControlPending
          ? 'Control Request Pending'
          : isEffectsAdmin
            ? 'Take Control'
            : 'Request Control'}
    </button>

    <!-- Display controller ownership errors -->
    {#if effectsControlStatus}
      <p class="mt-3 text-center text-sm text-red-400">
        {effectsControlStatus}
      </p>
    {/if}
    <div class="mt-10 grid grid-cols-5 gap-2">
      {#each effects as effect}
          <button
            type="button"
            onclick={() => activeTab = effect}
            class={`rounded-lg px-3 py-3 text-sm font-semibold text-white transition-colors ${
              activeTab === effect
                  ? 'bg-blue-600'
                  : 'bg-slate-800 hover:bg-slate-700'
            }`}
          >
            {effect}
          </button>
      {/each}
  </div>
  <!-- Configuration panel for selected effect -->
  <div class="mt-6 rounded-lg bg-slate-900 p-6 text-left">
    <h2 class="text-xl font-semibold text-white">
        {activeTab} Configuration
    </h2>

    <p class="mt-2 text-sm text-slate-400">
        Configure the {activeTab.toLowerCase()} effect.
    </p>
    {#if activeTab === 'Blink'}

      <!-- Select the physical Blink layer to configure -->
      <div class="mt-6 grid grid-cols-4 gap-2">
        {#each blinkLayers as layer}
            <button
              type="button"
              onclick={() => selectBlinkLayer(layer)}
              class={`rounded-lg px-3 py-2 text-sm font-semibold text-white transition-colors ${
                  activeBlinkLayer === layer
                    ? 'bg-blue-600'
                    : 'bg-slate-800 hover:bg-slate-700'
              }`}
            >
              Layer {layer}
            </button>
        {/each}
      </div>

      <!-- Live preview of the calculated LED color -->
      <div class="mt-6">
        <div class="flex items-center justify-between">
            <span class="text-sm font-medium text-slate-300">
              Color Preview
            </span>
            <span class="text-xs text-slate-400">
              RGB ({blinkOutputRed}, {blinkOutputGreen}, {blinkOutputBlue})
            </span>
        </div>

        <div
            class="mt-2 h-14 w-full rounded-lg border border-slate-700"
            style={`background-color: rgb(${blinkPreviewRed}, ${blinkPreviewGreen}, ${blinkPreviewBlue})`}
        ></div>
      </div>

      <!-- Red channel ratio -->
      <div class="mt-6">
        <label for="blink-red" class="block text-sm font-medium text-slate-300">
            Red: {blinkRed}
        </label>

        <input
            id="blink-red"
            disabled={!blinkLayersLoaded[activeBlinkLayer]}
            type="range"
            min="0"
            max="255"
            step="1"
            bind:value={blinkRed}
            class="mt-3 w-full cursor-pointer accent-red-500"
        />
      </div>

      <!-- Green channel ratio -->
      <div class="mt-6">
        <label for="blink-green" class="block text-sm font-medium text-slate-300">
            Green: {blinkGreen}
        </label>

        <input
            id="blink-green"
            disabled={!blinkLayersLoaded[activeBlinkLayer]}
            type="range"
            min="0"
            max="255"
            step="1"
            bind:value={blinkGreen}
            class="mt-3 w-full cursor-pointer accent-green-500"
        />
      </div>

      <!-- Blue channel ratio -->
      <div class="mt-6">
        <label for="blink-blue" class="block text-sm font-medium text-slate-300">
            Blue: {blinkBlue}
        </label>

        <input
            id="blink-blue"
            disabled={!blinkLayersLoaded[activeBlinkLayer]}
            type="range"
            min="0"
            max="255"
            step="1"
            bind:value={blinkBlue}
            class="mt-3 w-full cursor-pointer accent-blue-500"
        />
      </div>

      <!-- Brightness as a percentage of the configured maximum -->
      <div class="mt-6">
        <label for="blink-brightness" class="block text-sm font-medium text-slate-300">
            Brightness: {blinkBrightness}%
        </label>

        <input
            id="blink-brightness"
            disabled={!blinkLayersLoaded[activeBlinkLayer]}
            type="range"
            min="0"
            max="100"
            step="1"
            bind:value={blinkBrightness}
            class="mt-3 w-full cursor-pointer accent-blue-600"
        />
      </div>
      <div class="mt-6">
        <label for="blink-interval" class="block text-sm font-medium text-slate-300">
            Blink Interval: {blinkInterval} ms
        </label>

        <input
            id="blink-interval"
            disabled={!blinkLayersLoaded[activeBlinkLayer]}
            type="range"
            min="200"
            max="1500"
            step="50"
            bind:value={blinkInterval}
            class="mt-3 w-full cursor-pointer accent-blue-600"
        />
      </div>

      <!-- Save the selected layer's configuration -->
      <button
        type="button"
        disabled={!effectsConnected || 
                  !isEffectsOwner || 
                  !blinkLayersLoaded[activeBlinkLayer] || 
                  blinkSavePending}
        onclick={saveBlinkLayer}
        class="mt-8 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white hover:bg-green-500 disabled:cursor-not-allowed disabled:opacity-50"
      >
        Save Layer {activeBlinkLayer}
      </button>

      <!-- Display the ESP32's configuration save result -->
      {#if blinkSaveStatus}
        <p class="mt-3 text-center text-sm text-slate-300">
          {blinkSaveStatus}
        </p>
      {/if}

      <button
        type="button"
        onclick={toggleBlink}
        disabled={!effectsConnected || 
                !isEffectsOwner || 
                activeLedMode === 'unknown' || 
                effectsTransitioning ||
                blinkModePending}
        class="mt-8 w-full rounded-lg bg-blue-600 px-6 py-3 font-semibold text-white hover:bg-blue-500 disabled:cursor-not-allowed disabled:opacity-50"
      >
        {activeLedMode === 'blink' ? 'Deactivate Blink' : 'Activate Blink'}
      </button>
    {:else if activeTab === 'Fade'}

    <!-- Select the physical Fade layer to configure -->
    <div class="mt-6 grid grid-cols-4 gap-2">
      {#each blinkLayers as layer}
        <button
          type="button"
          onclick={() => activeFadeLayer = layer}
          class={`rounded-lg px-3 py-2 text-sm font-semibold text-white transition-colors ${
            activeFadeLayer === layer
              ? 'bg-blue-600'
              : 'bg-slate-800 hover:bg-slate-700'
          }`}
        >
          Layer {layer}
        </button>
      {/each}
    </div>
    <!-- Select how many colors participate in the Fade sequence -->
    <div class="mt-6">
      <p class="text-sm font-medium text-slate-300">
        Number of Colors
      </p>

      <div class="mt-3 flex gap-6">
        <label class="flex cursor-pointer items-center gap-2 text-sm text-slate-300">
          <input
            type="radio"
            name="fade-color-count"
            value="2"
            checked={fadeConfigs[activeFadeLayer].colorCount === 2}
            onchange={() => fadeConfigs[activeFadeLayer].colorCount = 2}
            class="accent-blue-600"
          />
          2 Colors
        </label>

        <label class="flex cursor-pointer items-center gap-2 text-sm text-slate-300">
          <input
            type="radio"
            name="fade-color-count"
            value="3"
            checked={fadeConfigs[activeFadeLayer].colorCount === 3}
            onchange={() => fadeConfigs[activeFadeLayer].colorCount = 3}
            class="accent-blue-600"
          />
          3 Colors
        </label>
      </div>
      <!-- Configure the selected layer's Fade colors -->
      <div class="mt-6 grid grid-cols-3 gap-3">
        {#each fadeConfigs[activeFadeLayer].colors.slice(0, fadeConfigs[activeFadeLayer].colorCount) as color, index}
          <div>
            <label
              for={`fade-color-${index}`}
              class="mb-2 block text-center text-sm font-medium text-slate-300"
            >
              Color {index + 1}
            </label>

            <input
              id={`fade-color-${index}`}
              type="color"
              value={color}
              oninput={(event) => {
                fadeConfigs[activeFadeLayer].colors[index] = event.currentTarget.value;
                fadeConfigs = [...fadeConfigs];
              }}
              class="h-16 w-full cursor-pointer rounded-lg border border-slate-700 bg-transparent"
            />
          </div>
        {/each}
      </div>
    </div>

    <!-- Brightness percentage for the selected Fade layer -->
    <div class="mt-6">
      <label for="fade-brightness" class="block text-sm font-medium text-slate-300">
        Brightness: {fadeConfigs[activeFadeLayer].brightness}%
      </label>

      <input
        id="fade-brightness"
        type="range"
        min="0"
        max="100"
        step="1"
        value={fadeConfigs[activeFadeLayer].brightness}
        oninput={(event) => {
          fadeConfigs[activeFadeLayer].brightness = Number(event.currentTarget.value);
          fadeConfigs = [...fadeConfigs];
        }}
        class="mt-3 w-full cursor-pointer accent-blue-600"
      />
    </div>

    <!-- Number of interpolation steps between consecutive Fade colors -->
    <div class="mt-6">
      <label for="fade-steps" class="block text-sm font-medium text-slate-300">
        Fade Transition: {fadeConfigs[activeFadeLayer].transitionSteps} steps
      </label>

      <p class="mt-1 text-xs text-slate-400">
        Higher values produce slower transitions. The default is 200 steps;
        actual duration depends on the LED controller's update rate.
      </p>

      <input
        id="fade-steps"
        type="range"
        min="100"
        max="500"
        step="50"
        value={fadeConfigs[activeFadeLayer].transitionSteps}
        oninput={(event) => {
          fadeConfigs[activeFadeLayer].transitionSteps = Number(event.currentTarget.value);
          fadeConfigs = [...fadeConfigs];
        }}
        class="mt-3 w-full cursor-pointer accent-blue-600"
      />
    </div>

    <!-- Save the selected Fade layer's configuration -->
    <button
      type="button"
      onclick={saveFadeLayer}
      disabled={!effectsConnected ||
                !isEffectsOwner ||
                fadeSavePending}
      class="mt-8 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white hover:bg-green-500 disabled:cursor-not-allowed disabled:opacity-50"
    >
      Save Layer {activeFadeLayer}
    </button>

    <!-- Display the ESP32's Fade configuration save result -->
    {#if fadeSaveStatus}
      <p class="mt-3 text-center text-sm text-slate-300">
        {fadeSaveStatus}
      </p>
    {/if}

    <!-- Activate or deactivate Fade through the LED controller -->
    <button
      type="button"
      onclick={toggleFade}
      disabled={!effectsConnected ||
                !isEffectsOwner ||
                activeLedMode === 'unknown' ||
                effectsTransitioning}
      class="mt-8 w-full rounded-lg bg-blue-600 px-6 py-3 font-semibold text-white hover:bg-blue-500 disabled:cursor-not-allowed disabled:opacity-50"
    >
      {activeLedMode === 'fade' ? 'Deactivate Fade' : 'Activate Fade'}
    </button>
  
  {:else if activeTab === 'Pockets'}

  <!-- Static visualization of the Pockets effect -->
  <div class="mt-6 rounded-lg border border-slate-700 bg-slate-900 p-6">

    <svg
      viewBox="0 0 320 200"
      class="mx-auto w-full max-w-sm"
      role="img"
      aria-label="LED cube with a spherical color pocket"
    >
      {#each Array.from({ length: 8 }, (_, i) => i) as z}
        {#each Array.from({ length: 8 }, (_, i) => 7 - i) as y}
          {#each Array.from({ length: 8 }, (_, i) => i) as x}
            <circle
              cx={160 + (x - y) * 12}
              cy={112 + (x + y) * 4 - z * 13}
              r="3"
              fill={
                (x - 3.5) ** 2 +
                (y - 3.5) ** 2 +
                (z - 3.5) ** 2 <= 7
                  ? '#60a5fa'
                  : '#ef4444'
              }
              opacity="0.85"
            />
          {/each}
        {/each}
      {/each}
    </svg>

    <h3 class="mt-4 text-center text-lg font-semibold text-white">
      Pockets
    </h3>

    <p class="mt-3 text-center text-sm text-slate-300">
      A spherical color pocket travels through the cube,
      expanding and contracting while the pocket and
      background independently transition between random colors.
    </p>

  </div>

  <!-- Activate or deactivate the Pockets effect -->
  <button
    type="button"
    onclick={togglePockets}
    disabled={!effectsConnected ||
              !isEffectsOwner ||
              activeLedMode === 'unknown' ||
              effectsTransitioning ||
              pocketsModePending}
    class="mt-8 w-full rounded-lg bg-blue-600 px-6 py-3 font-semibold text-white hover:bg-blue-500 disabled:cursor-not-allowed disabled:opacity-50"
  >
    {activeLedMode === 'pockets'
      ? 'Deactivate Pockets'
      : 'Activate Pockets'}
  </button>

  {#if pocketsStatus}
    <p class="mt-3 text-center text-sm text-slate-300">
      {pocketsStatus}
    </p>
  {/if}

  {:else if activeTab === 'Draw'}
    <Draw socket={effectsSocket} connected={effectsConnected} owner={isEffectsOwner}
      mode={activeLedMode} transitioning={effectsTransitioning} />

  {:else if activeTab === "Rubik's Cube"}
    <button type="button"
      onclick={() => sendRubik(activeLedMode === 'rubik' ? 'rubik_deactivate' : 'rubik_activate')}
      disabled={!effectsConnected || !isEffectsOwner || !rubikLoaded || rubikPending ||
        effectsTransitioning || activeLedMode === 'unknown'}
      class="mt-6 w-full rounded-lg bg-blue-600 px-4 py-3 font-semibold text-white disabled:opacity-50">
      {activeLedMode === 'rubik' ? 'Deactivate Cube' : 'Activate Cube'}
    </button>
    <p class="mt-4 text-sm text-slate-400">
      Changing size resets the puzzle. Clockwise is viewed from the right, back, or top
      of the physical cube, looking toward its center.
    </p>
    <label for="rubik-size" class="mt-4 block text-sm text-slate-300">Puzzle size</label>
    <select id="rubik-size" bind:value={rubikSize}
      onchange={(event) => sendRubik('rubik_reset', { size: Number(event.currentTarget.value) })}
      disabled={!effectsConnected || !isEffectsOwner || !rubikLoaded || rubikPending ||
        effectsTransitioning || activeLedMode !== 'rubik'}
      class="mt-2 w-full rounded-lg bg-slate-800 p-3 text-white disabled:opacity-50">
      {#each [2, 3, 4, 5, 6] as size}
        <option value={size}>{size}×{size}×{size}</option>
      {/each}
    </select>
    {#each [{ axis: 0, name: 'X: left to right' }, { axis: 1, name: 'Y: front to back' }, { axis: 2, name: 'Z: bottom to top' }] as dimension}
      <h3 class="mt-5 font-semibold text-white">{dimension.name}</h3>
      {#each Array.from({ length: rubikSize }, (_, index) => index) as layer}
        <div class="mt-2 grid grid-cols-3 items-center gap-2 text-sm text-slate-300">
          <span>Layer {layer + 1}</span>
          <button type="button" onclick={() => sendRubik('rubik_turn', { axis: dimension.axis, layer, direction: 0 })}
            disabled={!effectsConnected || !isEffectsOwner || rubikPending || effectsTransitioning || activeLedMode !== 'rubik'}
            class="rounded bg-slate-700 px-2 py-2 text-white disabled:opacity-50">Clockwise</button>
          <button type="button" onclick={() => sendRubik('rubik_turn', { axis: dimension.axis, layer, direction: 1 })}
            disabled={!effectsConnected || !isEffectsOwner || rubikPending || effectsTransitioning || activeLedMode !== 'rubik'}
            class="rounded bg-slate-700 px-2 py-2 text-white disabled:opacity-50">Counterclockwise</button>
        </div>
      {/each}
    {/each}
    <h3 class="mt-5 font-semibold text-white">Rotate the whole cube</h3>
    <div class="mt-2 grid grid-cols-2 gap-2">
      {#each [{ name: 'Turn left', axis: 2, direction: 0 }, { name: 'Turn right', axis: 2, direction: 1 }, { name: 'Flip up', axis: 0, direction: 0 }, { name: 'Flip down', axis: 0, direction: 1 }, { name: 'Tilt left', axis: 1, direction: 0 }, { name: 'Tilt right', axis: 1, direction: 1 }] as flip}
        <button type="button" onclick={() => sendRubik('rubik_flip', { axis: flip.axis, direction: flip.direction })}
          disabled={!effectsConnected || !isEffectsOwner || rubikPending || effectsTransitioning || activeLedMode !== 'rubik'}
          class="rounded bg-slate-700 px-2 py-2 text-white disabled:opacity-50">{flip.name}</button>
      {/each}
    </div>
    <div class="mt-5 grid grid-cols-2 gap-2">
      <button type="button" onclick={() => sendRubik('rubik_scramble')}
        disabled={!effectsConnected || !isEffectsOwner || rubikPending || effectsTransitioning || activeLedMode !== 'rubik'}
        class="rounded bg-green-700 px-3 py-3 text-white disabled:opacity-50">Scramble</button>
      <button type="button" onclick={() => sendRubik('rubik_reset', { size: rubikSize })}
        disabled={!effectsConnected || !isEffectsOwner || rubikPending || effectsTransitioning || activeLedMode !== 'rubik'}
        class="rounded bg-slate-700 px-3 py-3 text-white disabled:opacity-50">Reset solved</button>
    </div>
    {#if rubikStatus}<p role="status" class="mt-3 text-sm text-red-400">{rubikStatus}</p>{/if}

  {:else if activeTab === 'Text'}
    <!-- Configure the scrolling message -->
    <div class="mt-6">
      <label for="text-message" class="block text-sm font-medium text-slate-300">
        Message ({textMessage.length}/12)
      </label>

      <input
        id="text-message"
        type="text"
        maxlength="12"
        bind:value={textMessage}
        disabled={!textConfigLoaded || !isEffectsOwner}
        class="mt-3 w-full rounded-lg border border-slate-700 bg-slate-800 px-3 py-3 text-white"
      />

      <button
        type="button"
        onclick={saveTextMessage}
        disabled={!effectsConnected || !isEffectsOwner || !textConfigLoaded ||
                  textSavePending || textMessage.length === 0}
        class="mt-3 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white disabled:opacity-50"
      >
        Save Message
      </button>
    </div>

      <!-- Configure the default color for scrolling text -->
      <div class="mt-6">
        <label for="text-default-color" class="block text-sm font-medium text-slate-300">
          Default Text Color
        </label>

        <input
          id="text-default-color"
          type="color"
          value={textDefaultColor}
          oninput={(event) => {
            textDefaultColor = event.currentTarget.value;
            textCharacterColors = Array(12).fill(textDefaultColor);
          }}
          disabled={!textConfigLoaded || !isEffectsOwner}
          class="mt-3 h-14 w-full cursor-pointer rounded-lg border border-slate-700 bg-transparent"
        />

        <button
          type="button"
          onclick={saveTextDefaultColor}
          disabled={!effectsConnected || !isEffectsOwner ||
                    !textConfigLoaded || textSavePending}
          class="mt-3 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white disabled:opacity-50"
        >
          Save Default Color
        </button>
      </div>

      <!-- Configure an individual RGB color for each message character -->
      <div class="mt-6">
        <h3 class="text-sm font-medium text-slate-300">
          Character Colors
        </h3>

        <div class="mt-3 grid grid-cols-3 gap-3">
          {#each [...textMessage] as character, index}
            <div>
              <label
                for={`text-character-${index}`}
                class="mb-2 block text-center text-sm text-slate-300"
              >
                {character === ' ' ? 'Space' : character} ({index + 1})
              </label>

              <input
                id={`text-character-${index}`}
                type="color"
                value={textCharacterColors[index] ?? textDefaultColor}
                disabled={!textConfigLoaded || !isEffectsOwner || textSavePending}
                oninput={(event) => {
                  textCharacterColors[index] = event.currentTarget.value;
                  textCharacterColors = [...textCharacterColors];
                }}
                class="h-12 w-full cursor-pointer rounded-lg border border-slate-700 bg-transparent"
              />

              <button
                type="button"
                onclick={() => saveTextCharacterColor(index)}
                disabled={!effectsConnected || !isEffectsOwner ||
                          !textConfigLoaded || textSavePending}
                class="mt-2 w-full rounded-lg bg-green-600 px-2 py-2 text-xs font-semibold text-white disabled:opacity-50"
              >
                Save
              </button>
            </div>
          {/each}
        </div>
      </div>

      <!-- Configure how quickly text advances by one column -->
      <div class="mt-6">
        <label for="text-scroll-interval" class="block text-sm font-medium text-slate-300">
          Scroll Interval: {textScrollInterval} ms
        </label>

        <input
          id="text-scroll-interval"
          type="range"
          min="50"
          max="2000"
          step="50"
          bind:value={textScrollInterval}
          disabled={!textConfigLoaded || !isEffectsOwner}
          class="mt-3 w-full cursor-pointer accent-blue-600"
        />

        <button
          type="button"
          onclick={saveTextScrollInterval}
          disabled={!effectsConnected || !isEffectsOwner ||
                    !textConfigLoaded || textSavePending}
          class="mt-3 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white disabled:opacity-50"
        >
          Save Scroll Speed
        </button>
      </div>

      <!-- Select the scrolling animation behavior -->
      <div class="mt-6">
        <label for="text-animation-style" class="block text-sm font-medium text-slate-300">
          Animation Style
        </label>

        <select
          id="text-animation-style"
          bind:value={textAnimationStyle}
          disabled={!textConfigLoaded || !isEffectsOwner || textSavePending}
          class="mt-3 w-full rounded-lg border border-slate-700 bg-slate-800 px-3 py-3 text-white"
        >
          <option value={TEXT_STYLE_STANDARD}>Standard Scrolling</option>
          <option value={TEXT_STYLE_WEAVE}>Vertical Weaving</option>
          <option value={TEXT_STYLE_MOVING_FACE}>Moving Face</option>
        </select>

        <button
          type="button"
          onclick={saveTextAnimationStyle}
          disabled={!effectsConnected || !isEffectsOwner ||
                    !textConfigLoaded || textSavePending}
          class="mt-3 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white disabled:opacity-50"
        >
          Save Animation Style
        </button>
      </div>
      
      <!-- Configure vertical weaving animation -->
      {#if textAnimationStyle === TEXT_STYLE_WEAVE}
        <fieldset
          disabled={!textConfigLoaded || !isEffectsOwner || textSavePending}
          class="mt-6 rounded-lg border border-slate-700 p-4"
        >
          <legend class="px-2 font-semibold text-white">
            Vertical Weaving
          </legend>

          <!-- Select weaving pattern -->
          <label for="text-weave-pattern" class="block text-sm text-slate-300">
            Weave Pattern
          </label>

          <select
            id="text-weave-pattern"
            bind:value={textWeaveConfig.pattern}
            class="mt-2 w-full rounded-lg bg-slate-800 px-3 py-3 text-white"
          >
            <option value={TEXT_WEAVE_SINE}>Sine Wave</option>
            <option value={TEXT_WEAVE_ZIGZAG}>Zigzag</option>
            <option value={TEXT_WEAVE_ALTERNATING}>Alternating</option>
            <option value={TEXT_WEAVE_STAIRCASE}>Staircase</option>
            <option value={TEXT_WEAVE_CUSTOM}>Custom Pattern</option>
          </select>

          {#if textWeaveConfig.pattern === TEXT_WEAVE_CUSTOM}
            <!-- Configure custom signed vertical offsets -->
            <div class="mt-6">
              <label for="text-custom-pattern" class="block text-sm text-slate-300">
                Custom Pattern
              </label>

              <input
                id="text-custom-pattern"
                type="text"
                bind:value={textCustomPatternInput}
                class="mt-2 w-full rounded-lg bg-slate-800 px-3 py-3 text-white"
              />

              <p class="mt-2 text-xs text-slate-400">
                Enter 1-12 comma-separated integers between -5 and 5.
                Positive values move letters upward.
              </p>
            </div>
          {:else}
            <!-- Configure vertical displacement -->
            <div class="mt-6">
              <label for="text-weave-amplitude" class="block text-sm text-slate-300">
                Amplitude: {textWeaveConfig.amplitude} layers
              </label>

              <input
                id="text-weave-amplitude"
                type="range"
                min="0"
                max="5"
                step="1"
                bind:value={textWeaveConfig.amplitude}
                class="mt-3 w-full cursor-pointer accent-blue-600"
              />
            </div>

            <!-- Configure repeating pattern wavelength -->
            <div class="mt-6">
              <label for="text-weave-wavelength" class="block text-sm text-slate-300">
                Wavelength: {textWeaveConfig.wavelength} characters
              </label>

              <input
                id="text-weave-wavelength"
                type="range"
                min="2"
                max="12"
                step="1"
                bind:value={textWeaveConfig.wavelength}
                class="mt-3 w-full cursor-pointer accent-blue-600"
              />
            </div>
          {/if}

          <!-- Configure independent weaving speed -->
          <div class="mt-6">
            <label for="text-weave-interval" class="block text-sm text-slate-300">
              Weave Interval: {textWeaveConfig.interval_ms} ms
            </label>

            <input
              id="text-weave-interval"
              type="range"
              min="50"
              max="2000"
              step="50"
              bind:value={textWeaveConfig.interval_ms}
              class="mt-3 w-full cursor-pointer accent-blue-600"
            />
          </div>

          <!-- Allow letters to extend beyond the display -->
          <label class="mt-6 flex items-center gap-3 text-sm text-slate-300">
            <input
              type="checkbox"
              bind:checked={textWeaveConfig.allow_clipping}
              class="accent-blue-600"
            />
            Allow Vertical Clipping
          </label>

          <p class="mt-2 text-xs text-slate-400">
            Allow portions of letters to disappear above or below the cube.
          </p>

          <!-- Save complete weaving configuration -->
          <button
            type="button"
            onclick={saveTextWeaveConfig}
            disabled={!effectsConnected || textSavePending}
            class="mt-6 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white disabled:opacity-50"
          >
            Save Weaving Configuration
          </button>
        </fieldset>
      {/if}

      <!-- Configure moving face animation -->
      {#if textAnimationStyle === TEXT_STYLE_MOVING_FACE}
        <fieldset
          disabled={!textConfigLoaded || !isEffectsOwner || textSavePending}
          class="mt-6 rounded-lg border border-slate-700 p-4"
        >
          <legend class="px-2 font-semibold text-white">
            Moving Face
          </legend>

          <!-- Explain moving-face depth orientation -->
          <p class="text-xs text-slate-400">
            Depth 0 is the front face.
            Depth 7 is the back face.
          </p>

          <!-- Select fixed or bouncing depth -->
          <label for="text-depth-mode" class="block text-sm text-slate-300">
            Depth Mode
          </label>

          <select
            id="text-depth-mode"
            bind:value={textDepthConfig.mode}
            class="mt-2 w-full rounded-lg bg-slate-800 px-3 py-3 text-white"
          >
            <option value={TEXT_DEPTH_FIXED}>Fixed Depth</option>
            <option value={TEXT_DEPTH_BOUNCE}>Bouncing Depth</option>
          </select>

          {#if textDepthConfig.mode === TEXT_DEPTH_FIXED}
            <!-- Configure stationary depth position -->
            <div class="mt-6">
              <label for="text-fixed-depth" class="block text-sm text-slate-300">
                Fixed Depth: {textDepthConfig.fixed_depth}
              </label>

              <input
                id="text-fixed-depth"
                type="range"
                min="0"
                max="7"
                step="1"
                bind:value={textDepthConfig.fixed_depth}
                class="mt-3 w-full cursor-pointer accent-blue-600"
              />
            </div>
          {:else}
            <!-- Configure minimum bouncing depth -->
            <div class="mt-6">
              <label for="text-min-depth" class="block text-sm text-slate-300">
                Minimum Depth: {textDepthConfig.min_depth}
              </label>

              <input
                id="text-min-depth"
                type="range"
                min="0"
                max="6"
                step="1"
                bind:value={textDepthConfig.min_depth}
                class="mt-3 w-full cursor-pointer accent-blue-600"
              />
            </div>

            <!-- Configure maximum bouncing depth -->
            <div class="mt-6">
              <label for="text-max-depth" class="block text-sm text-slate-300">
                Maximum Depth: {textDepthConfig.max_depth}
              </label>

              <input
                id="text-max-depth"
                type="range"
                min="1"
                max="7"
                step="1"
                bind:value={textDepthConfig.max_depth}
                class="mt-3 w-full cursor-pointer accent-blue-600"
              />
            </div>

            <!-- Configure independent depth movement speed -->
            <div class="mt-6">
              <label for="text-depth-interval" class="block text-sm text-slate-300">
                Depth Interval: {textDepthConfig.interval_ms} ms
              </label>

              <input
                id="text-depth-interval"
                type="range"
                min="50"
                max="2000"
                step="50"
                bind:value={textDepthConfig.interval_ms}
                class="mt-3 w-full cursor-pointer accent-blue-600"
              />
            </div>

            {#if textDepthConfig.min_depth >= textDepthConfig.max_depth}
              <p class="mt-3 text-sm text-red-400">
                Minimum depth must be less than maximum depth.
              </p>
            {/if}
          {/if}

          <!-- Save complete moving face configuration -->
          <button
            type="button"
            onclick={saveTextDepthConfig}
            disabled={!effectsConnected || textSavePending ||
                      textDepthConfig.min_depth >= textDepthConfig.max_depth}
            class="mt-6 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white disabled:opacity-50"
          >
            Save Depth Configuration
          </button>
        </fieldset>
      {/if}

      <!-- Restore individual character colors -->
      <button
        type="button"
        onclick={resetTextColors}
        disabled={!effectsConnected || !isEffectsOwner ||
                  !textConfigLoaded || textSavePending}
        class="mt-6 w-full rounded-lg bg-slate-700 px-6 py-3 font-semibold text-white hover:bg-slate-600 disabled:opacity-50"
      >
        Reset Character Colors
      </button>

      <!-- Restore the message, colors, and scrolling interval -->
      <button
        type="button"
        onclick={resetTextConfig}
        disabled={!effectsConnected || !isEffectsOwner ||
                  !textConfigLoaded || textSavePending}
        class="mt-3 w-full rounded-lg bg-slate-700 px-6 py-3 font-semibold text-white hover:bg-slate-600 disabled:opacity-50"
      >
        Reset Text Configuration
      </button>

      <!-- Display firmware command results -->
      {#if textStatus}
        <p class="mt-3 text-center text-sm text-slate-300">
          {textStatus}
        </p>
      {/if}

      <!-- Activate or deactivate scrolling text -->
      <button
        type="button"
        onclick={toggleText}
        disabled={!effectsConnected || !isEffectsOwner ||
                  !textConfigLoaded || activeLedMode === 'unknown' ||
                  effectsTransitioning || textModePending}
        class="mt-8 w-full rounded-lg bg-blue-600 px-6 py-3 font-semibold text-white hover:bg-blue-500 disabled:opacity-50"
      >
        {activeLedMode === 'text' ? 'Deactivate Text' : 'Activate Text'}
      </button>

  {:else if activeTab === 'Audio EQ'}

    <!-- Configure Audio EQ LED zones -->
    <div class="mt-6">

      <!-- Low frequency zone -->
      <div>
        <div class="flex items-center justify-between">
          <label
            for="eq-low-levels"
            class="text-sm font-medium text-slate-300"
          >
            Low Frequency Zone
          </label>

          <span class="text-sm text-slate-400">
            {eqLowLevels} LEDs
          </span>
        </div>

        <div class="mt-3 flex items-center gap-4">
          <input
            id="eq-low-levels"
            type="range"
            min="0"
            max="8"
            step="1"
            bind:value={eqLowLevels}
            disabled={!eqConfigLoaded || !isEffectsOwner || eqSavePending}
            style:accent-color={eqLowColor}
            class="w-full cursor-pointer"
          />

          <input
            type="color"
            bind:value={eqLowColor}
            disabled={!eqConfigLoaded || !isEffectsOwner || eqSavePending}
            class="h-12 w-16 cursor-pointer rounded-lg border border-slate-700 bg-transparent"
          />
        </div>
      </div>

      <!-- Mid frequency zone -->
      <div class="mt-6">
        <div class="flex items-center justify-between">
          <label
            for="eq-mid-levels"
            class="text-sm font-medium text-slate-300"
          >
            Mid Frequency Zone
          </label>

          <span class="text-sm text-slate-400">
            {eqMidLevels} LEDs
          </span>
        </div>

        <div class="mt-3 flex items-center gap-4">
          <input
            id="eq-mid-levels"
            type="range"
            min="0"
            max="8"
            step="1"
            bind:value={eqMidLevels}
            disabled={!eqConfigLoaded || !isEffectsOwner || eqSavePending}
            style:accent-color={eqMidColor}
            class="w-full cursor-pointer"
          />

          <input
            type="color"
            bind:value={eqMidColor}
            disabled={!eqConfigLoaded || !isEffectsOwner || eqSavePending}
            class="h-12 w-16 cursor-pointer rounded-lg border border-slate-700 bg-transparent"
          />
        </div>
      </div>

      <!-- High frequency zone -->
      <div class="mt-6">
        <div class="flex items-center justify-between">
          <label
            for="eq-high-levels"
            class="text-sm font-medium text-slate-300"
          >
            High Frequency Zone
          </label>

          <span class="text-sm text-slate-400">
            {eqHighLevels} LEDs
          </span>
        </div>

        <div class="mt-3 flex items-center gap-4">
          <input
            id="eq-high-levels"
            type="range"
            min="0"
            max="8"
            step="1"
            bind:value={eqHighLevels}
            disabled={!eqConfigLoaded || !isEffectsOwner || eqSavePending}
            style:accent-color={eqHighColor}
            class="w-full cursor-pointer"
          />

          <input
            type="color"
            bind:value={eqHighColor}
            disabled={!eqConfigLoaded || !isEffectsOwner || eqSavePending}
            class="h-12 w-16 cursor-pointer rounded-lg border border-slate-700 bg-transparent"
          />
        </div>
      </div>

      <!-- Display total LED allocation -->
      <div class="mt-6 rounded-lg bg-slate-800 p-4">
        <div class="flex items-center justify-between">
          <span class="text-sm font-medium text-slate-300">
            LED Allocation
          </span>

          <span
            class={`text-sm font-semibold ${
              eqLowLevels + eqMidLevels + eqHighLevels === 8
                ? 'text-green-400'
                : 'text-red-400'
            }`}
          >
            {eqLowLevels + eqMidLevels + eqHighLevels} / 8
          </span>
        </div>
      </div>

      <!-- Save Audio EQ configuration -->
      <button
        type="button"
        onclick={saveEqConfig}
        disabled={!effectsConnected || !isEffectsOwner ||
                  !eqConfigLoaded || eqSavePending ||
                  eqLowLevels + eqMidLevels + eqHighLevels !== 8}
        class="mt-6 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white hover:bg-green-500 disabled:opacity-50"
      >
        {eqSavePending ? 'Saving...' : 'Save Audio EQ'}
      </button>

      <!-- Digital microphone noise floor calibration -->
      <button
        type="button"
        onclick={calibrateDigitalAudio}
        disabled={!effectsConnected || !isEffectsOwner ||
                  eqCalibrationPending}
        class="mt-6 w-full rounded-lg bg-slate-700 px-6 py-3 font-semibold text-white hover:bg-slate-600 disabled:opacity-50"
      >
        {eqCalibrationPending
          ? 'Requesting Calibration...'
          : 'Calibrate Digital Audio'}
      </button>

      {#if eqCalibrationStatus}
        <p class="mt-3 text-center text-sm text-slate-300">
          {eqCalibrationStatus}
        </p>
      {/if}

      <!-- Activate or deactivate Audio EQ -->
      <button
        type="button"
        onclick={toggleEq}
        disabled={!effectsConnected ||
                  !isEffectsOwner ||
                  !eqConfigLoaded ||
                  activeLedMode === 'unknown' ||
                  effectsTransitioning ||
                  eqModePending}
        class="mt-8 w-full rounded-lg bg-blue-600 px-6 py-3 font-semibold text-white hover:bg-blue-500 disabled:cursor-not-allowed disabled:opacity-50"
      >
        {activeLedMode === 'audio_eq'
          ? 'Deactivate Audio EQ'
          : 'Activate Audio EQ'}
      </button>

      <!-- Display firmware command result -->
      {#if eqStatus}
        <p class="mt-3 text-center text-sm text-slate-300">
          {eqStatus}
        </p>
      {/if}

    </div>
  
  {:else if activeTab === 'Analog Pulse'}

    <!-- Configure Analog Pulse frequency zones -->
    <div class="mt-6">

      <!-- Low frequency zone -->
      <div>
        <div class="flex items-center justify-between">
          <label for="analog-low-levels"
            class="text-sm font-medium text-slate-300">
            Low Frequency Zone
          </label>

          <span class="text-sm text-slate-400">
            {analogLowLevels} Layers
          </span>
        </div>

        <div class="mt-3 flex items-center gap-4">
          <input
            id="analog-low-levels"
            type="range"
            min="0"
            max={"8"}
            step="1"
            bind:value={analogLowLevels}
            disabled={!analogConfigLoaded || !isEffectsOwner || analogSavePending}
            style:accent-color={analogLowColor}
            class="w-full cursor-pointer"
          />

          <input
            type="color"
            aria-label="Low frequency color"
            bind:value={analogLowColor}
            disabled={!analogConfigLoaded || !isEffectsOwner || analogSavePending}
            class="h-12 w-16 cursor-pointer rounded-lg border border-slate-700 bg-transparent"
          />
        </div>
      </div>

      <!-- Mid frequency zone -->
      <div class="mt-6">
        <div class="flex items-center justify-between">
          <label for="analog-mid-levels"
            class="text-sm font-medium text-slate-300">
            Mid Frequency Zone
          </label>

          <span class="text-sm text-slate-400">
            {analogMidLevels} Layers
          </span>
        </div>

        <div class="mt-3 flex items-center gap-4">
          <input
            id="analog-mid-levels"
            type="range"
            min="0"
            max={"8"}
            step="1"
            bind:value={analogMidLevels}
            disabled={!analogConfigLoaded || !isEffectsOwner || analogSavePending}
            style:accent-color={analogMidColor}
            class="w-full cursor-pointer"
          />

          <input
            type="color"
            aria-label="Mid frequency color"
            bind:value={analogMidColor}
            disabled={!analogConfigLoaded || !isEffectsOwner || analogSavePending}
            class="h-12 w-16 cursor-pointer rounded-lg border border-slate-700 bg-transparent"
          />
        </div>
      </div>

      <!-- High frequency zone -->
      <div class="mt-6">
        <div class="flex items-center justify-between">
          <label for="analog-high-levels"
            class="text-sm font-medium text-slate-300">
            High Frequency Zone
          </label>

          <span class="text-sm text-slate-400">
            {analogHighLevels} Layers
          </span>
        </div>

        <div class="mt-3 flex items-center gap-4">
          <input
            id="analog-high-levels"
            type="range"
            min="0"
            max={"8"}
            step="1"
            bind:value={analogHighLevels}
            disabled={!analogConfigLoaded || !isEffectsOwner || analogSavePending}
            style:accent-color={analogHighColor}
            class="w-full cursor-pointer"
          />

          <input
            type="color"
            aria-label="High frequency color"
            bind:value={analogHighColor}
            disabled={!analogConfigLoaded || !isEffectsOwner || analogSavePending}
            class="h-12 w-16 cursor-pointer rounded-lg border border-slate-700 bg-transparent"
          />
        </div>
      </div>

      <!-- Display total physical layer allocation -->
      <div class="mt-6 rounded-lg bg-slate-800 p-4">
        <div class="flex items-center justify-between">
          <span class="text-sm font-medium text-slate-300">
            Layer Allocation
          </span>

          <span class={`text-sm font-semibold ${
            analogLowLevels + analogMidLevels + analogHighLevels === 8
              ? 'text-green-400'
              : 'text-red-400'
          }`}>
            {analogLowLevels + analogMidLevels + analogHighLevels} / 8
          </span>
        </div>
      </div>

      <!-- Save Analog Pulse configuration -->
      <button
        type="button"
        onclick={saveAnalogConfig}
        disabled={!effectsConnected || !isEffectsOwner ||
                  !analogConfigLoaded || analogSavePending ||
                  analogLowLevels + analogMidLevels + analogHighLevels !== 8}
        class="mt-6 w-full rounded-lg bg-green-600 px-6 py-3 font-semibold text-white hover:bg-green-500 disabled:opacity-50"
      >
        {analogSavePending ? 'Saving...' : 'Save Analog Pulse'}
      </button>

      <!-- Activate or deactivate Analog Pulse -->
      <button
        type="button"
        onclick={toggleAnalog}
        disabled={!effectsConnected || !isEffectsOwner ||
                  !analogConfigLoaded ||
                  activeLedMode === 'unknown' ||
                  effectsTransitioning || analogModePending}
        class="mt-8 w-full rounded-lg bg-blue-600 px-6 py-3 font-semibold text-white hover:bg-blue-500 disabled:cursor-not-allowed disabled:opacity-50"
      >
        {activeLedMode === 'analog_pulse'
          ? 'Deactivate Analog Pulse'
          : 'Activate Analog Pulse'}
      </button>

      <!-- Display firmware command result -->
      {#if analogStatus}
        <p class="mt-3 text-center text-sm text-slate-300">
          {analogStatus}
        </p>
      {/if}

    </div>
  
  {/if}
  </div>
  </div>
</main>