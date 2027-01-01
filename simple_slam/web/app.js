(() => {
  "use strict";

  // =========================================================================
  // 1. Extensible Top Bar Tabs & Buttons Configuration
  //    新しいビュータブや上部ボタンを追加したい場合はここを編集します。
  //    (C++側で server_->registerAction / registerTriggerServiceAction を使うと
  //     サーバー連携ボタンも自動で上部バーに表示されます)
  // =========================================================================
  const VIEW_TABS = [
    { id: "global", label: "3D Map",   pane: "pane-3d",     layout: "global" },
    { id: "local",  label: "Local 3D", pane: "pane-3d",     layout: "local"  },
    { id: "split",  label: "Split 3D", pane: "pane-3d",     layout: "split"  },
    { id: "grid",   label: "2D Grid",  pane: "pane-grid",   layout: null     },
    { id: "logs",   label: "Logs",     pane: "pane-logs",   layout: null     },
    { id: "manage", label: "Manage",   pane: "pane-manage", layout: null     },
  ];

  // クライアント側の上部タブ型ボタン定義（独自ボタンを追加しやすい構造）
  const CLIENT_TOP_BUTTONS = [
    {
      id: "btn-follow",
      label: () => {
        const names = { off: "Follow: Off", lookat: "Follow: Orbit", topdown: "Follow: Top" };
        return names[state.followMode] || "Follow";
      },
      isActive: () => state.followMode !== "off",
      onClick: () => {
        const order = ["off", "lookat", "topdown"];
        const next = order[(order.indexOf(state.followMode) + 1) % order.length];
        setFollowMode(next);
      },
    },
    {
      id: "btn-reset-cam",
      label: () => "Reset View",
      onClick: () => {
        globalScene.resetCamera(state.robotPos);
        localScene.resetCamera(state.robotPos);
        grid2d.fitToView();
      },
    },
    {
      id: "btn-clear-viewer",
      label: () => "Clear",
      onClick: () => {
        clearViewerDisplay();
        sendServerAction("viewer_reset", {});
      },
    },
    {
      id: "btn-controls",
      label: () => "Controls",
      isActive: () => !document.getElementById("controls-panel").classList.contains("hidden"),
      onClick: () => {
        document.getElementById("controls-panel").classList.toggle("hidden");
        refreshClientButtons();
      },
    },
    {
      id: "btn-drawer",
      label: () => "Log Drawer",
      isActive: () => document.getElementById("log-drawer").classList.contains("open"),
      onClick: () => {
        document.getElementById("log-drawer").classList.toggle("open");
        refreshClientButtons();
        resizeAllCanvases();
      },
    },
    // --- カスタムボタン追加例 ---
    // {
    //   id: "btn-custom",
    //   label: () => "Custom Action",
    //   style: "default", // "default" | "primary" | "danger"
    //   onClick: () => sendServerAction("my_custom_action", {}),
    // },
  ];

  // =========================================================================
  // 2. Shared Application State
  // =========================================================================
  const BIN_TYPE = {
    GLOBAL_MAP: 0x01,
    LOCAL_MAP: 0x02,
    CURRENT_CLOUD: 0x03,
    PATH: 0x04,
    GRID_MAP: 0x05,
  };

  const state = {
    activeTab: "global",
    followMode: "lookat", // "off" | "lookat" | "topdown"
    cameraMode: "orbit",  // "orbit" | "topdown"
    pointSize: 2.5,
    zMin: -1.0,
    zMax: 4.0,
    layers: {
      global: true,
      local: false,
      current: true,
      path: true,
      grid2d: false,
      floor: true,
      axes: true,
    },
    hasPose: false,
    hasOdom: false,
    mapPose: identityMat4(),
    odomPose: identityMat4(),
    robotPos: [0, 0, 0],
    robotYaw: 0,
    tfSource: "waiting...",
    counts: { global: 0, local: 0, current: 0, path: 0 },
    clients: 1,
    pathData: null,
    gridMeta: null,
    logs: [],
    logFilterLevel: "ALL",
    logSearch: "",
    serverActions: [],
    system: {
      launchFiles: [],
      launchSig: null,
      launchDirInitialized: false,
      defaultLaunchFile: "",
      pendingLaunchFile: "",
      activeMode: "none",
      conflict: { active: false, peer_id: "simple_localization", peer_label: "simple_localization", peer_port: 8082, launch_file: "", managed_by_peer: false, nodes: [] },
      nav: {
        available: false,
        can_manual: false,
        can_goal: false,
        twist_mode: "auto",
        lastTwistMode: "auto",
        ems: false,
        max_vx: 0.6,
        max_vy: 0.4,
        max_w: 1.2,
        holonomic: false,
        goal: null,
        goalMode: false,
        goalDrag: null,
        joystickOpen: false,
        joyVx: 0,
        joyVy: 0,
        joyW: 0,
        joyActive: false,
      },
      explorer: {
        available: false,
        state: "idle",
      },
      pluginVisible: {
        explorer: localStorage.getItem("simple_slam_plugin_vis_explorer") !== "false",
      },
      slam: { running: false, launch_file: "", uptime_sec: 0 },
      rosbag: { recording: false, default_dir: "~/rosbag", dir: "~/rosbag", output_path: "", duration_sec: 0, topic_count: 0 },
      topics: [],
      topicSig: null,
      selectedTopics: new Set(),
      knownTopics: new Set(),
      topicSearch: "",
      dirInitialized: false,
      metrics: null,
      cpuHistory: [],
      memHistory: [],
      bagMgr: {
        dir: "~/rosbag",
        resolvedDir: "",
        exists: true,
        bags: [],
        totalBytes: 0,
        diskFreeGb: 0,
        diskTotalGb: 0,
        selected: new Set(),
        search: "",
        pendingDeleteNames: [],
      },
      mapMgr: {
        dirInitialized: false,
        dir: "~/map",
        resolvedDir: "",
        exists: true,
        maps: [],
        totalBytes: 0,
        diskFreeGb: 0,
        diskTotalGb: 0,
        selected: new Set(),
        search: "",
        activeName: "",
        pendingDeleteNames: [],
        previewMode: "split", // "split" | "3d" | "2d"
        pointSize: 2.5,
        show2dOverlay: true,
        loadSeq: 0,
        abortCtrl: null,
        active3dInfo: "",
        active2dInfo: "",
      },
      manageSubtab: "maps", // "maps" | "bags" | "params" | "sensors"
      diag: {
        items: [],
        filterLevel: "ALL",
        search: "",
        staleTimeoutSec: 5.0,
      },
      cfgMgr: {
        dirInitialized: false,
        files: [],
        activeFile: "",
        fullPath: "",
        params: [],
        draftValues: new Map(), // key -> string
        rawOriginal: "",
        rawDraft: "",
        mode: "form", // "form" | "raw"
        search: "",
        showListToast: false,
      },
      viewers: {
        rosPeers: new Map(),
        probeState: new Map(),
        probeSeq: 0,
      },
    },
  };

  // =========================================================================
  // 3. Minimal Column-Major Mat4 Math Helpers (Z-Up ROS Coordinate System)
  // =========================================================================
  function identityMat4() {
    return new Float32Array([
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1,
    ]);
  }

  function mat4Multiply(a, b) {
    const out = new Float32Array(16);
    for (let c = 0; c < 4; c++) {
      const b0 = b[c * 4 + 0];
      const b1 = b[c * 4 + 1];
      const b2 = b[c * 4 + 2];
      const b3 = b[c * 4 + 3];
      out[c * 4 + 0] = a[0] * b0 + a[4] * b1 + a[8]  * b2 + a[12] * b3;
      out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9]  * b2 + a[13] * b3;
      out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
      out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
    }
    return out;
  }

  function mat4Perspective(fovRad, aspect, near, far) {
    const f = 1.0 / Math.tan(fovRad / 2);
    const nf = 1.0 / (near - far);
    const out = new Float32Array(16);
    out[0] = f / aspect;
    out[5] = f;
    out[10] = (far + near) * nf;
    out[11] = -1;
    out[14] = 2 * far * near * nf;
    return out;
  }

  function mat4LookAt(eye, target, up) {
    let zx = eye[0] - target[0];
    let zy = eye[1] - target[1];
    let zz = eye[2] - target[2];
    let len = Math.hypot(zx, zy, zz) || 1;
    zx /= len; zy /= len; zz /= len;

    let xx = up[1] * zz - up[2] * zy;
    let xy = up[2] * zx - up[0] * zz;
    let xz = up[0] * zy - up[1] * zx;
    len = Math.hypot(xx, xy, xz);
    if (len < 1e-6) {
      xx = 1; xy = 0; xz = 0;
    } else {
      xx /= len; xy /= len; xz /= len;
    }

    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;

    const out = new Float32Array(16);
    out[0] = xx; out[4] = xy; out[8]  = xz; out[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
    out[1] = yx; out[5] = yy; out[9]  = yz; out[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
    out[2] = zx; out[6] = zy; out[10] = zz; out[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
    out[3] = 0;  out[7] = 0;  out[11] = 0;  out[15] = 1;
    return out;
  }

  function mat4Scale(m, s) {
    const out = new Float32Array(m);
    for (let i = 0; i < 12; i++) out[i] *= s;
    return out;
  }

  function mat4Invert(m) {
    const out = new Float32Array(16);
    const m00 = m[0], m01 = m[1], m02 = m[2], m03 = m[3];
    const m10 = m[4], m11 = m[5], m12 = m[6], m13 = m[7];
    const m20 = m[8], m21 = m[9], m22 = m[10], m23 = m[11];
    const m30 = m[12], m31 = m[13], m32 = m[14], m33 = m[15];
    const b00 = m00 * m11 - m01 * m10, b01 = m00 * m12 - m02 * m10, b02 = m00 * m13 - m03 * m10;
    const b03 = m01 * m12 - m02 * m11, b04 = m01 * m13 - m03 * m11, b05 = m02 * m13 - m03 * m12;
    const b06 = m20 * m31 - m21 * m30, b07 = m20 * m32 - m22 * m30, b08 = m20 * m33 - m23 * m30;
    const b09 = m21 * m32 - m22 * m31, b10 = m21 * m33 - m23 * m31, b11 = m22 * m33 - m23 * m32;
    let det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
    if (Math.abs(det) < 1e-12) return null;
    det = 1.0 / det;
    out[0] = (m11 * b11 - m12 * b10 + m13 * b09) * det;
    out[1] = (m02 * b10 - m01 * b11 - m03 * b09) * det;
    out[2] = (m31 * b05 - m32 * b04 + m33 * b03) * det;
    out[3] = (m22 * b04 - m21 * b05 - m23 * b03) * det;
    out[4] = (m12 * b08 - m10 * b11 - m13 * b07) * det;
    out[5] = (m00 * b11 - m02 * b08 + m03 * b07) * det;
    out[6] = (m32 * b02 - m30 * b05 - m33 * b01) * det;
    out[7] = (m20 * b05 - m22 * b02 + m23 * b01) * det;
    out[8] = (m10 * b10 - m11 * b08 + m13 * b06) * det;
    out[9] = (m01 * b08 - m00 * b10 - m03 * b06) * det;
    out[10] = (m30 * b04 - m31 * b02 + m33 * b00) * det;
    out[11] = (m21 * b02 - m20 * b04 - m23 * b00) * det;
    out[12] = (m11 * b07 - m10 * b09 - m12 * b06) * det;
    out[13] = (m00 * b09 - m01 * b07 + m02 * b06) * det;
    out[14] = (m31 * b01 - m30 * b03 - m32 * b00) * det;
    out[15] = (m20 * b03 - m21 * b01 + m22 * b00) * det;
    return out;
  }

  // =========================================================================
  // 4. Pure WebGL 3D SLAM Renderer (Zero External Dependencies / Offline-safe)
  // =========================================================================
  class SlamScene3D {
    constructor(canvas, mode) {
      this.canvas = canvas;
      this.mode = mode; // "global" | "local"
      this.gl = canvas.getContext("webgl", { antialias: true, alpha: false, powerPreference: "high-performance" });
      if (!this.gl) {
        console.error("WebGL not supported");
        return;
      }

      // Camera spherical parameters around target (Z-up)
      this.cam = {
        target: [0, 0, 0],
        yaw: -Math.PI * 0.75,
        pitch: 0.65,
        distance: mode === "local" ? 18 : 35,
      };
      this.preview = {
        zMin: -1.0,
        zMax: 4.0,
        pointSize: 2.5,
        showGrid2d: true,
        boundsCenter: [0, 0, 0],
        boundsDist: 25,
      };

      this.buffers = {
        global:  { vbo: null, count: 0 },
        local:   { vbo: null, count: 0 },
        current: { vbo: null, count: 0 },
        path:    { vbo: null, count: 0 },
        floor:   { vbo: null, count: 0 },
        axes:    { vbo: null, count: 0 },
        goal:    { vbo: null, count: 0 },
        quad:    { vbo: null, tex: null, hasData: false },
      };
      this._lastVp = null;

      this._initShaders();
      this._initStaticGeometry();
      this._bindInteractions();
      this.resize();
    }

    _compileShader(type, src) {
      const gl = this.gl;
      const s = gl.createShader(type);
      gl.shaderSource(s, src);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
        console.error("Shader error:", gl.getShaderInfoLog(s));
      }
      return s;
    }

    _createProgram(vsSrc, fsSrc) {
      const gl = this.gl;
      const p = gl.createProgram();
      gl.attachShader(p, this._compileShader(gl.VERTEX_SHADER, vsSrc));
      gl.attachShader(p, this._compileShader(gl.FRAGMENT_SHADER, fsSrc));
      gl.linkProgram(p);
      if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
        console.error("Program link error:", gl.getProgramInfoLog(p));
      }
      return p;
    }

    _initShaders() {
      // Point Cloud Shader (Rainbow by Z or Flat color)
      this.progPoints = this._createProgram(
        `
        attribute vec3 a_pos;
        uniform mat4 u_mvp;
        uniform float u_pointSize;
        uniform int u_colorMode; // 0: flat, 1: rainbow Z
        uniform vec4 u_flatColor;
        uniform float u_zMin;
        uniform float u_zMax;
        varying vec4 v_color;

        vec3 turboRainbow(float t) {
          t = clamp(t, 0.0, 1.0);
          float r = clamp(1.5 - abs(4.0 * t - 3.0), 0.0, 1.0);
          float g = clamp(1.5 - abs(4.0 * t - 2.0), 0.0, 1.0);
          float b = clamp(1.5 - abs(4.0 * t - 1.0), 0.0, 1.0);
          return vec3(r, g, b);
        }

        void main() {
          gl_Position = u_mvp * vec4(a_pos, 1.0);
          gl_PointSize = u_pointSize;
          if (u_colorMode == 1) {
            float t = (a_pos.z - u_zMin) / max(0.001, u_zMax - u_zMin);
            v_color = vec4(turboRainbow(t), 1.0);
          } else {
            v_color = u_flatColor;
          }
        }
        `,
        `
        precision mediump float;
        varying vec4 v_color;
        void main() {
          vec2 c = gl_PointCoord - vec2(0.5);
          if (dot(c, c) > 0.25) discard;
          gl_FragColor = v_color;
        }
        `
      );

      // Colored Line Shader (xyz + rgba)
      this.progLines = this._createProgram(
        `
        attribute vec3 a_pos;
        attribute vec4 a_col;
        uniform mat4 u_mvp;
        uniform float u_alpha;
        varying vec4 v_col;
        void main() {
          gl_Position = u_mvp * vec4(a_pos, 1.0);
          v_col = vec4(a_col.rgb, a_col.a * u_alpha);
        }
        `,
        `
        precision mediump float;
        varying vec4 v_col;
        void main() {
          gl_FragColor = v_col;
        }
        `
      );

      // Flat Line Shader (xyz only, uniform color - for Path)
      this.progFlatLine = this._createProgram(
        `
        attribute vec3 a_pos;
        uniform mat4 u_mvp;
        void main() {
          gl_Position = u_mvp * vec4(a_pos, 1.0);
        }
        `,
        `
        precision mediump float;
        uniform vec4 u_color;
        void main() {
          gl_FragColor = u_color;
        }
        `
      );

      // Textured Quad Shader (for 2D OccupancyGrid plane in 3D)
      this.progQuad = this._createProgram(
        `
        attribute vec3 a_pos;
        attribute vec2 a_uv;
        uniform mat4 u_mvp;
        varying vec2 v_uv;
        void main() {
          gl_Position = u_mvp * vec4(a_pos, 1.0);
          v_uv = a_uv;
        }
        `,
        `
        precision mediump float;
        uniform sampler2D u_tex;
        uniform float u_alpha;
        varying vec2 v_uv;
        void main() {
          vec4 c = texture2D(u_tex, v_uv);
          gl_FragColor = vec4(c.rgb, c.a * u_alpha);
        }
        `
      );
    }

    _initStaticGeometry() {
      const gl = this.gl;

      // Ground grid (-50m..+50m, step 2m)
      const gridVerts = [];
      const half = 50;
      const step = 2;
      for (let i = -half; i <= half; i += step) {
        const major = (i % 10 === 0);
        const c = major ? 0.25 : 0.15;
        const a = major ? 0.8 : 0.5;
        gridVerts.push(i, -half, -0.06, c, c, c + 0.04, a,  i, half, -0.06, c, c, c + 0.04, a);
        gridVerts.push(-half, i, -0.06, c, c, c + 0.04, a,  half, i, -0.06, c, c, c + 0.04, a);
      }
      this.buffers.floor.vbo = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.floor.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(gridVerts), gl.STATIC_DRAW);
      this.buffers.floor.count = gridVerts.length / 7;

      // Coordinate axes (X=Red, Y=Green, Z=Blue, length 1.0m)
      const axesVerts = new Float32Array([
        0, 0, 0,  1, 0.2, 0.2, 1,   1, 0, 0,  1, 0.2, 0.2, 1,
        0, 0, 0,  0.2, 1, 0.3, 1,   0, 1, 0,  0.2, 1, 0.3, 1,
        0, 0, 0,  0.25, 0.55, 1, 1, 0, 0, 1,  0.25, 0.55, 1, 1,
      ]);
      this.buffers.axes.vbo = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.axes.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, axesVerts, gl.STATIC_DRAW);
      this.buffers.axes.count = 6;

      this.buffers.quad.vbo = gl.createBuffer();
      this.buffers.quad.tex = gl.createTexture();
    }

    uploadFloat32(key, float32Array, count) {
      if (!this.gl) return;
      const gl = this.gl;
      const b = this.buffers[key];
      if (!b.vbo) b.vbo = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, b.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, float32Array, gl.DYNAMIC_DRAW);
      b.count = count;
    }

    uploadGridTexture(meta, rgbaPixels) {
      if (!this.gl) return;
      const gl = this.gl;
      const x0 = meta.originX;
      const y0 = meta.originY;
      const x1 = x0 + meta.width * meta.resolution;
      const y1 = y0 + meta.height * meta.resolution;
      const z = -0.05;

      const quad = new Float32Array([
        x0, y0, z, 0, 0,
        x1, y0, z, 1, 0,
        x0, y1, z, 0, 1,
        x1, y1, z, 1, 1,
      ]);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.quad.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, quad, gl.DYNAMIC_DRAW);

      gl.bindTexture(gl.TEXTURE_2D, this.buffers.quad.tex);
      gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, meta.width, meta.height, 0, gl.RGBA, gl.UNSIGNED_BYTE, rgbaPixels);
      gl.bindTexture(gl.TEXTURE_2D, null);
      this.buffers.quad.hasData = true;
    }

    resetCamera(center) {
      if (this.mode === "preview") {
        const c = center || this.preview.boundsCenter;
        this.cam.target = [c[0], c[1], c[2]];
        this.cam.yaw = -Math.PI * 0.75;
        this.cam.pitch = 0.65;
        this.cam.distance = Math.max(3.0, this.preview.boundsDist || 25);
        return;
      }
      this.cam.target = [center[0], center[1], center[2]];
      this.cam.yaw = -Math.PI * 0.75;
      this.cam.pitch = state.cameraMode === "topdown" ? Math.PI * 0.495 : 0.65;
      this.cam.distance = this.mode === "local" ? 18 : 35;
    }

    fitPointCloud(floats, count) {
      if (!floats || count <= 0) {
        this.preview.boundsCenter = [0, 0, 0];
        this.preview.boundsDist = 25;
        this.resetCamera();
        return;
      }
      let minX = Infinity, maxX = -Infinity;
      let minY = Infinity, maxY = -Infinity;
      let minZ = Infinity, maxZ = -Infinity;
      const step = Math.max(1, Math.floor(count / 4000));
      const zSamples = [];
      for (let i = 0; i < count; i += step) {
        const x = floats[i * 3];
        const y = floats[i * 3 + 1];
        const z = floats[i * 3 + 2];
        if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
        if (z < minZ) minZ = z;
        if (z > maxZ) maxZ = z;
        zSamples.push(z);
      }
      if (!Number.isFinite(minX)) return;
      zSamples.sort((a, b) => a - b);
      const zLow = zSamples[Math.floor(zSamples.length * 0.02)] ?? minZ;
      const zHigh = zSamples[Math.min(zSamples.length - 1, Math.floor(zSamples.length * 0.98))] ?? maxZ;
      this.preview.zMin = zLow;
      this.preview.zMax = zHigh > zLow + 0.1 ? zHigh : zLow + 1.0;

      const cx = (minX + maxX) * 0.5;
      const cy = (minY + maxY) * 0.5;
      const cz = (minZ + maxZ) * 0.5;
      const radius = Math.max(1.5, Math.hypot(maxX - minX, maxY - minY, maxZ - minZ) * 0.5);
      this.preview.boundsCenter = [cx, cy, cz];
      this.preview.boundsDist = Math.min(350, Math.max(4.0, radius * 1.9));
      this.resetCamera();
    }

    fitGridBounds(meta) {
      if (!meta || this.buffers.global.count > 0) return;
      const cx = meta.originX + meta.width * meta.resolution * 0.5;
      const cy = meta.originY + meta.height * meta.resolution * 0.5;
      const span = Math.max(meta.width, meta.height) * meta.resolution;
      this.preview.boundsCenter = [cx, cy, 0];
      this.preview.boundsDist = Math.min(350, Math.max(4.0, span * 1.1));
      this.resetCamera();
    }

    clearAll() {
      const empty = new Float32Array(0);
      this.uploadFloat32("global", empty, 0);
      this.uploadFloat32("local", empty, 0);
      this.uploadFloat32("current", empty, 0);
      this.uploadFloat32("path", empty, 0);
      this.buffers.quad.hasData = false;
    }

    resize() {
      if (!this.gl) return;
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.max(1, Math.floor(this.canvas.clientWidth * dpr));
      const h = Math.max(1, Math.floor(this.canvas.clientHeight * dpr));
      if (this.canvas.width !== w || this.canvas.height !== h) {
        this.canvas.width = w;
        this.canvas.height = h;
      }
    }

    _pan(dx, dy) {
      const scale = this.cam.distance * 0.0018;
      const isTopDown = this.mode !== "preview" && (state.cameraMode === "topdown" || state.followMode === "topdown");
      const yaw = isTopDown ? -Math.PI * 0.5 : this.cam.yaw;
      const sinY = Math.sin(yaw);
      const cosY = Math.cos(yaw);
      // Right vector in XY plane
      const rx = -sinY;
      const ry = cosY;
      // Forward vector in XY plane
      const fx = -cosY;
      const fy = -sinY;
      this.cam.target[0] += (-dx * rx + dy * fx) * scale;
      this.cam.target[1] += (-dx * ry + dy * fy) * scale;
    }

    _orbit(dx, dy) {
      if (this.mode !== "preview" && (state.cameraMode === "topdown" || state.followMode === "topdown")) {
        this._pan(dx, dy);
        return;
      }
      this.cam.yaw -= dx * 0.006;
      this.cam.pitch = Math.max(-1.45, Math.min(1.55, this.cam.pitch + dy * 0.006));
    }

    _zoom(factor) {
      this.cam.distance = Math.max(1.5, Math.min(400, this.cam.distance * factor));
    }

    screenToGround(clientX, clientY, groundZ = 0) {
      if (!this._lastVp) return null;
      const inv = mat4Invert(this._lastVp);
      if (!inv) return null;
      const rect = this.canvas.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return null;
      const nx = ((clientX - rect.left) / rect.width) * 2 - 1;
      const ny = 1 - ((clientY - rect.top) / rect.height) * 2;
      const unproj = (nz) => {
        const x = inv[0] * nx + inv[4] * ny + inv[8] * nz + inv[12];
        const y = inv[1] * nx + inv[5] * ny + inv[9] * nz + inv[13];
        const z = inv[2] * nx + inv[6] * ny + inv[10] * nz + inv[14];
        const w = inv[3] * nx + inv[7] * ny + inv[11] * nz + inv[15];
        return Math.abs(w) < 1e-8 ? null : [x / w, y / w, z / w];
      };
      const p0 = unproj(-1);
      const p1 = unproj(1);
      if (!p0 || !p1) return null;
      const dz = p1[2] - p0[2];
      if (Math.abs(dz) < 1e-6) return null;
      const t = (groundZ - p0[2]) / dz;
      if (t < 0 || !isFinite(t)) return null;
      return [p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]), groundZ];
    }

    _drawGoalMarker(vp, gx, gy, gz, yaw, color) {
      const gl = this.gl;
      const L = 1.25;
      const H = 0.35;
      const cosY = Math.cos(yaw), sinY = Math.sin(yaw);
      const tipX = gx + L * cosY, tipY = gy + L * sinY;
      const lwX = tipX - H * Math.cos(yaw - 0.55), lwY = tipY - H * Math.sin(yaw - 0.55);
      const rwX = tipX - H * Math.cos(yaw + 0.55), rwY = tipY - H * Math.sin(yaw + 0.55);
      const [r, g, b] = color;
      const a = 1.0;
      const verts = [
        gx, gy, gz + 0.05, r, g, b, a,  tipX, tipY, gz + 0.05, r, g, b, a,
        tipX, tipY, gz + 0.05, r, g, b, a,  lwX, lwY, gz + 0.05, r, g, b, a,
        tipX, tipY, gz + 0.05, r, g, b, a,  rwX, rwY, gz + 0.05, r, g, b, a,
        gx, gy, gz, r, g, b, a,  gx, gy, gz + 0.65, r, g, b, a,
      ];
      const segs = 20;
      const rad = 0.35;
      for (let i = 0; i < segs; i++) {
        const a0 = (i / segs) * Math.PI * 2;
        const a1 = ((i + 1) / segs) * Math.PI * 2;
        verts.push(
          gx + rad * Math.cos(a0), gy + rad * Math.sin(a0), gz + 0.05, r, g, b, a,
          gx + rad * Math.cos(a1), gy + rad * Math.sin(a1), gz + 0.05, r, g, b, a
        );
      }
      if (!this.buffers.goal.vbo) this.buffers.goal.vbo = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.goal.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(verts), gl.DYNAMIC_DRAW);
      this.buffers.goal.count = verts.length / 7;
      this._drawColoredLines(this.buffers.goal, vp, 1.0);
    }

    _bindInteractions() {
      const c = this.canvas;
      let dragging = false;
      let mode = "orbit";
      let lastX = 0, lastY = 0;

      c.addEventListener("contextmenu", (e) => e.preventDefault());

      c.addEventListener("mousedown", (e) => {
        if (this.mode !== "preview" && state.system.nav.goalMode && e.button === 0) {
          const z = state.hasPose ? state.robotPos[2] : 0;
          const pt = this.screenToGround(e.clientX, e.clientY, z);
          if (pt) {
            state.system.nav.goalDrag = { x: pt[0], y: pt[1], z: pt[2], yaw: 0 };
            mode = "goal";
            dragging = true;
            return;
          }
        }
        dragging = true;
        lastX = e.clientX;
        lastY = e.clientY;
        mode = (e.button === 2 || e.button === 1 || e.shiftKey) ? "pan" : "orbit";
      });

      window.addEventListener("mousemove", (e) => {
        if (!dragging) return;
        if (mode === "goal" && state.system.nav.goalDrag) {
          const g = state.system.nav.goalDrag;
          const pt = this.screenToGround(e.clientX, e.clientY, g.z);
          if (pt) {
            const dx = pt[0] - g.x, dy = pt[1] - g.y;
            if (Math.hypot(dx, dy) > 0.08) g.yaw = Math.atan2(dy, dx);
          }
          return;
        }
        const dx = e.clientX - lastX;
        const dy = e.clientY - lastY;
        lastX = e.clientX;
        lastY = e.clientY;
        if (mode === "pan") {
          this._pan(dx, dy);
        } else {
          this._orbit(dx, dy);
        }
      });

      window.addEventListener("mouseup", () => {
        if (dragging && mode === "goal" && state.system.nav.goalDrag) {
          const g = state.system.nav.goalDrag;
          state.system.nav.goalDrag = null;
          setGoalMode(false);
          sendServerAction("set_goal", { x: g.x, y: g.y, z: g.z, yaw: g.yaw });
        }
        dragging = false;
      });

      c.addEventListener("wheel", (e) => {
        e.preventDefault();
        this._zoom(e.deltaY > 0 ? 1.12 : 0.89);
      }, { passive: false });

      // Touch support (smartphones / tablets: 1-finger orbit, 2-finger pinch/pan, double-tap reset)
      let lastTouchDist = 0;
      let lastTouchCenter = null;
      let lastTapTime = 0;

      c.addEventListener("touchstart", (e) => {
        e.preventDefault();
        if (e.touches.length === 1) {
          const now = Date.now();
          if (now - lastTapTime < 280) {
            this.resetCamera(this.mode === "preview" ? null : state.robotPos);
            lastTapTime = 0;
          } else {
            lastTapTime = now;
          }
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        } else if (e.touches.length === 2) {
          lastTapTime = 0;
          const t0 = e.touches[0], t1 = e.touches[1];
          lastTouchDist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
          lastTouchCenter = [(t0.clientX + t1.clientX) / 2, (t0.clientY + t1.clientY) / 2];
        }
      }, { passive: false });

      c.addEventListener("touchmove", (e) => {
        e.preventDefault();
        if (e.touches.length === 1) {
          const dx = e.touches[0].clientX - lastX;
          const dy = e.touches[0].clientY - lastY;
          if (Math.hypot(dx, dy) > 4) lastTapTime = 0;
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
          this._orbit(dx, dy);
        } else if (e.touches.length === 2) {
          const t0 = e.touches[0], t1 = e.touches[1];
          const dist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
          const center = [(t0.clientX + t1.clientX) / 2, (t0.clientY + t1.clientY) / 2];
          if (lastTouchDist > 0) {
            this._zoom(lastTouchDist / Math.max(1, dist));
          }
          if (lastTouchCenter) {
            this._pan(center[0] - lastTouchCenter[0], center[1] - lastTouchCenter[1]);
          }
          lastTouchDist = dist;
          lastTouchCenter = center;
        }
      }, { passive: false });

      c.addEventListener("touchend", (e) => {
        if (e.touches.length === 1) {
          // Smooth handoff when lifting one finger from a 2-finger pinch
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        }
        lastTouchDist = 0;
        lastTouchCenter = null;
      });
    }

    render() {
      if (!this.gl || this.canvas.clientWidth === 0 || this.canvas.clientHeight === 0) return;
      this.resize();
      const gl = this.gl;

      if (this.mode !== "preview" && state.hasPose && (state.followMode === "lookat" || state.followMode === "topdown")) {
        this.cam.target[0] = state.robotPos[0];
        this.cam.target[1] = state.robotPos[1];
        this.cam.target[2] = state.robotPos[2];
      }

      const isTopDown = this.mode !== "preview" && (state.cameraMode === "topdown" || state.followMode === "topdown");
      const pitch = isTopDown ? Math.PI * 0.495 : this.cam.pitch;
      const yaw = isTopDown ? -Math.PI * 0.5 : this.cam.yaw;

      const cosP = Math.cos(pitch);
      const eye = [
        this.cam.target[0] + this.cam.distance * cosP * Math.cos(yaw),
        this.cam.target[1] + this.cam.distance * cosP * Math.sin(yaw),
        this.cam.target[2] + this.cam.distance * Math.sin(pitch),
      ];

      const aspect = this.canvas.width / Math.max(1, this.canvas.height);
      const proj = mat4Perspective(Math.PI / 3.2, aspect, 0.1, 1000.0);
      const view = mat4LookAt(eye, this.cam.target, [0, 0, 1]);
      const vp = mat4Multiply(proj, view);
      this._lastVp = vp;

      gl.viewport(0, 0, this.canvas.width, this.canvas.height);
      gl.clearColor(0.06, 0.075, 0.10, 1.0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.enable(gl.DEPTH_TEST);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

      const dpr = Math.min(window.devicePixelRatio || 1, 2);

      if (this.mode === "preview") {
        this._drawColoredLines(this.buffers.floor, vp, 0.9);
        if (this.preview.showGrid2d && this.buffers.quad.hasData) {
          this._drawGridQuad(vp, 0.72);
        }
        if (this.buffers.global.count > 0) {
          this._drawPoints(this.buffers.global, vp, this.preview.pointSize * dpr, 1, [1, 1, 1, 1], this.preview.zMin, this.preview.zMax);
        }
        this._drawColoredLines(this.buffers.axes, vp, 0.9);
        return;
      }

      // 1. Ground Reference Grid
      if (state.layers.floor) {
        this._drawColoredLines(this.buffers.floor, vp, 1.0);
      }

      // 2. 2D OccupancyGrid Plane in 3D
      if (this.mode === "global" && state.layers.grid2d && this.buffers.quad.hasData) {
        this._drawGridQuad(vp, 0.65);
      }

      // 3. Point Clouds
      const ptSz = state.pointSize * dpr;

      if (this.mode === "global") {
        if (state.layers.global && this.buffers.global.count > 0) {
          this._drawPoints(this.buffers.global, vp, ptSz, 1, [1, 1, 1, 1]);
        }
        if (state.layers.local && this.buffers.local.count > 0) {
          this._drawPoints(this.buffers.local, vp, ptSz, 0, [0.18, 0.52, 1.0, 1.0]);
        }
        if (state.layers.current && this.buffers.current.count > 0) {
          this._drawPoints(this.buffers.current, vp, ptSz * 1.15, 0, [1.0, 1.0, 1.0, 1.0]);
        }
      } else {
        // Local Map dedicated view
        if (this.buffers.local.count > 0) {
          this._drawPoints(this.buffers.local, vp, ptSz * 1.1, 0, [0.18, 0.52, 1.0, 1.0]);
        }
        if (state.layers.current && this.buffers.current.count > 0) {
          this._drawPoints(this.buffers.current, vp, ptSz * 1.15, 0, [1.0, 1.0, 1.0, 0.9]);
        }
      }

      // 4. Optimized Path
      if (this.mode === "global" && state.layers.path && this.buffers.path.count >= 2) {
        this._drawFlatLineStrip(this.buffers.path, vp, [0.15, 0.95, 0.45, 1.0]);
      }

      // 5. Coordinate Axes (map origin, robot map pose, robot odom pose)
      if (state.layers.axes) {
        this._drawColoredLines(this.buffers.axes, vp, 0.85);
        if (state.hasPose) {
          const mvpMap = mat4Multiply(vp, state.mapPose);
          this._drawColoredLines(this.buffers.axes, mvpMap, 1.0);
        }
        if (this.mode === "global" && state.hasOdom) {
          const mvpOdom = mat4Multiply(vp, mat4Scale(state.odomPose, 0.6));
          this._drawColoredLines(this.buffers.axes, mvpOdom, 0.45);
        }
      }

      // 6. Active Navigation Goal / Goal Drag Preview (when mpc_navigation is active)
      if (this.mode === "global" && state.system.nav.available) {
        const g = state.system.nav.goal;
        if (Array.isArray(g) && g.length >= 4) {
          this._drawGoalMarker(vp, g[0], g[1], g[2], g[3], [0.98, 0.45, 0.96]);
        }
        const gd = state.system.nav.goalDrag;
        if (gd) {
          this._drawGoalMarker(vp, gd.x, gd.y, gd.z, gd.yaw, [0.22, 0.85, 0.98]);
        }
      }
    }

    _drawPoints(buf, mvp, pointSize, colorMode, flatColor, zMinOverride = null, zMaxOverride = null) {
      const gl = this.gl;
      const p = this.progPoints;
      gl.useProgram(p);
      gl.uniformMatrix4fv(gl.getUniformLocation(p, "u_mvp"), false, mvp);
      gl.uniform1f(gl.getUniformLocation(p, "u_pointSize"), pointSize);
      gl.uniform1i(gl.getUniformLocation(p, "u_colorMode"), colorMode);
      gl.uniform4fv(gl.getUniformLocation(p, "u_flatColor"), flatColor);
      gl.uniform1f(gl.getUniformLocation(p, "u_zMin"), zMinOverride !== null ? zMinOverride : state.zMin);
      gl.uniform1f(gl.getUniformLocation(p, "u_zMax"), zMaxOverride !== null ? zMaxOverride : state.zMax);

      gl.bindBuffer(gl.ARRAY_BUFFER, buf.vbo);
      const loc = gl.getAttribLocation(p, "a_pos");
      gl.enableVertexAttribArray(loc);
      gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.POINTS, 0, buf.count);
      gl.disableVertexAttribArray(loc);
    }

    _drawColoredLines(buf, mvp, alpha) {
      const gl = this.gl;
      const p = this.progLines;
      gl.useProgram(p);
      gl.uniformMatrix4fv(gl.getUniformLocation(p, "u_mvp"), false, mvp);
      gl.uniform1f(gl.getUniformLocation(p, "u_alpha"), alpha);

      gl.bindBuffer(gl.ARRAY_BUFFER, buf.vbo);
      const posLoc = gl.getAttribLocation(p, "a_pos");
      const colLoc = gl.getAttribLocation(p, "a_col");
      gl.enableVertexAttribArray(posLoc);
      gl.enableVertexAttribArray(colLoc);
      gl.vertexAttribPointer(posLoc, 3, gl.FLOAT, false, 28, 0);
      gl.vertexAttribPointer(colLoc, 4, gl.FLOAT, false, 28, 12);
      gl.drawArrays(gl.LINES, 0, buf.count);
      gl.disableVertexAttribArray(posLoc);
      gl.disableVertexAttribArray(colLoc);
    }

    _drawFlatLineStrip(buf, mvp, color) {
      const gl = this.gl;
      const p = this.progFlatLine;
      gl.useProgram(p);
      gl.uniformMatrix4fv(gl.getUniformLocation(p, "u_mvp"), false, mvp);
      gl.uniform4fv(gl.getUniformLocation(p, "u_color"), color);

      gl.bindBuffer(gl.ARRAY_BUFFER, buf.vbo);
      const loc = gl.getAttribLocation(p, "a_pos");
      gl.enableVertexAttribArray(loc);
      gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.LINE_STRIP, 0, buf.count);
      gl.disableVertexAttribArray(loc);
    }

    _drawGridQuad(mvp, alpha) {
      const gl = this.gl;
      const p = this.progQuad;
      gl.useProgram(p);
      gl.uniformMatrix4fv(gl.getUniformLocation(p, "u_mvp"), false, mvp);
      gl.uniform1f(gl.getUniformLocation(p, "u_alpha"), alpha);

      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, this.buffers.quad.tex);
      gl.uniform1i(gl.getUniformLocation(p, "u_tex"), 0);

      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.quad.vbo);
      const posLoc = gl.getAttribLocation(p, "a_pos");
      const uvLoc = gl.getAttribLocation(p, "a_uv");
      gl.enableVertexAttribArray(posLoc);
      gl.enableVertexAttribArray(uvLoc);
      gl.vertexAttribPointer(posLoc, 3, gl.FLOAT, false, 20, 0);
      gl.vertexAttribPointer(uvLoc, 2, gl.FLOAT, false, 20, 12);
      gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      gl.disableVertexAttribArray(posLoc);
      gl.disableVertexAttribArray(uvLoc);
    }
  }

  // =========================================================================
  // 5. Interactive 2D Occupancy Grid Renderer (Pan/Zoom + Path + Robot Arrow)
  // =========================================================================
  class GridMap2D {
    constructor(canvas, opts = {}) {
      this.canvas = canvas;
      this.isPreview = Boolean(opts.isPreview);
      this.infoElId = opts.infoElId !== undefined ? opts.infoElId : "grid-info";
      this.ctx = canvas.getContext("2d");
      this.offscreen = document.createElement("canvas");
      this.offCtx = this.offscreen.getContext("2d");
      this.meta = null;
      this.scale = 1.0;
      this.offsetX = 0;
      this.offsetY = 0;
      this.initializedView = false;
      this._bindInteractions();
    }

    updateMap(meta, rgbaBottomUp, forceFit = false) {
      this.meta = meta;
      this.offscreen.width = meta.width;
      this.offscreen.height = meta.height;
      const imgData = this.offCtx.createImageData(meta.width, meta.height);
      // Flip vertically so canvas top is +Y world
      const rowBytes = meta.width * 4;
      for (let y = 0; y < meta.height; y++) {
        const srcRow = (meta.height - 1 - y) * rowBytes;
        const dstRow = y * rowBytes;
        imgData.data.set(rgbaBottomUp.subarray(srcRow, srcRow + rowBytes), dstRow);
      }
      this.offCtx.putImageData(imgData, 0, 0);

      if (this.infoElId) {
        const el = document.getElementById(this.infoElId);
        if (el) {
          el.textContent = `Size: ${meta.width}x${meta.height} | Res: ${meta.resolution.toFixed(3)} m/px | Origin: (${meta.originX.toFixed(2)}, ${meta.originY.toFixed(2)})`;
        }
      }

      if (forceFit || !this.initializedView) {
        this.fitToView();
        this.initializedView = true;
      }
    }

    resize() {
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.max(1, Math.floor(this.canvas.clientWidth * dpr));
      const h = Math.max(1, Math.floor(this.canvas.clientHeight * dpr));
      if (this.canvas.width !== w || this.canvas.height !== h) {
        this.canvas.width = w;
        this.canvas.height = h;
      }
    }

    fitToView() {
      this.resize();
      if (!this.meta) return;
      const pad = 24;
      const sx = (this.canvas.width - pad * 2) / this.meta.width;
      const sy = (this.canvas.height - pad * 2) / this.meta.height;
      this.scale = Math.max(0.1, Math.min(sx, sy));
      this.offsetX = (this.canvas.width - this.meta.width * this.scale) * 0.5;
      this.offsetY = (this.canvas.height - this.meta.height * this.scale) * 0.5;
    }

    clear() {
      this.meta = null;
      this.initializedView = false;
      this.offscreen.width = 1;
      this.offscreen.height = 1;
      this.offCtx.clearRect(0, 0, 1, 1);
      this.ctx.fillStyle = "#161b24";
      this.ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
      if (this.infoElId) {
        const el = document.getElementById(this.infoElId);
        if (el) el.textContent = "Waiting for /map OccupancyGrid...";
      }
    }

    worldToCanvas(wx, wy) {
      const gx = (wx - this.meta.originX) / this.meta.resolution;
      const gy = this.meta.height - (wy - this.meta.originY) / this.meta.resolution;
      return [this.offsetX + gx * this.scale, this.offsetY + gy * this.scale];
    }

    canvasToWorld(clientX, clientY) {
      if (!this.meta) return null;
      const rect = this.canvas.getBoundingClientRect();
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const cx = (clientX - rect.left) * dpr;
      const cy = (clientY - rect.top) * dpr;
      const gx = (cx - this.offsetX) / this.scale;
      const gy = (cy - this.offsetY) / this.scale;
      const wx = this.meta.originX + gx * this.meta.resolution;
      const wy = this.meta.originY + (this.meta.height - gy) * this.meta.resolution;
      return [wx, wy];
    }

    render() {
      if (this.canvas.clientWidth === 0 || this.canvas.clientHeight === 0) return;
      this.resize();
      const ctx = this.ctx;
      ctx.fillStyle = "#161b24";
      ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);

      if (!this.meta) return;

      ctx.save();
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(this.offscreen, this.offsetX, this.offsetY, this.meta.width * this.scale, this.meta.height * this.scale);
      ctx.restore();

      if (this.isPreview) {
        // Draw subtle world origin (0,0) axes marker for saved 2D maps
        const [ox, oy] = this.worldToCanvas(0, 0);
        const [xx, xy] = this.worldToCanvas(1.0, 0);
        const [yx, yy] = this.worldToCanvas(0, 1.0);
        ctx.save();
        ctx.lineWidth = 2;
        ctx.strokeStyle = "#ef4444";
        ctx.beginPath();
        ctx.moveTo(ox, oy);
        ctx.lineTo(xx, xy);
        ctx.stroke();
        ctx.strokeStyle = "#22c55e";
        ctx.beginPath();
        ctx.moveTo(ox, oy);
        ctx.lineTo(yx, yy);
        ctx.stroke();
        ctx.restore();
        return;
      }

      // Overlay Optimized Path
      if (state.pathData && state.pathData.length >= 6) {
        ctx.beginPath();
        for (let i = 0; i < state.pathData.length; i += 3) {
          const [cx, cy] = this.worldToCanvas(state.pathData[i], state.pathData[i + 1]);
          if (i === 0) ctx.moveTo(cx, cy);
          else ctx.lineTo(cx, cy);
        }
        ctx.strokeStyle = "#22ee66";
        ctx.lineWidth = 2.5;
        ctx.stroke();
      }

      // Overlay Robot Position & Heading Arrow
      if (state.hasPose) {
        const [rx, ry] = this.worldToCanvas(state.robotPos[0], state.robotPos[1]);
        const yaw = state.robotYaw;
        ctx.save();
        ctx.translate(rx, ry);
        ctx.rotate(-yaw); // canvas Y is downward
        ctx.fillStyle = "#ef4444";
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(12, 0);
        ctx.lineTo(-8, -7);
        ctx.lineTo(-4, 0);
        ctx.lineTo(-8, 7);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
        ctx.restore();
      }

      // Overlay Active Goal & Goal Drag Preview on 2D Map
      if (!this.isPreview && state.system.nav.available) {
        const drawGoal2D = (gx, gy, yaw, color) => {
          const [cx, cy] = this.worldToCanvas(gx, gy);
          ctx.save();
          ctx.translate(cx, cy);
          ctx.rotate(-yaw);
          ctx.strokeStyle = color;
          ctx.fillStyle = color;
          ctx.lineWidth = 2.5;
          ctx.beginPath();
          ctx.arc(0, 0, 7, 0, Math.PI * 2);
          ctx.stroke();
          ctx.beginPath();
          ctx.moveTo(0, 0);
          ctx.lineTo(22, 0);
          ctx.stroke();
          ctx.beginPath();
          ctx.moveTo(26, 0);
          ctx.lineTo(17, -5);
          ctx.lineTo(17, 5);
          ctx.closePath();
          ctx.fill();
          ctx.restore();
        };
        const g = state.system.nav.goal;
        if (Array.isArray(g) && g.length >= 4) drawGoal2D(g[0], g[1], g[3], "#f472b6");
        const gd = state.system.nav.goalDrag;
        if (gd) drawGoal2D(gd.x, gd.y, gd.yaw, "#38bdf8");
      }
    }

    _bindInteractions() {
      const c = this.canvas;
      let dragging = false;
      let goalDragging = false;
      let lastX = 0, lastY = 0;

      c.addEventListener("mousedown", (e) => {
        if (!this.isPreview && state.system.nav.goalMode && e.button === 0) {
          const wpt = this.canvasToWorld(e.clientX, e.clientY);
          if (wpt) {
            const z = state.hasPose ? state.robotPos[2] : 0;
            state.system.nav.goalDrag = { x: wpt[0], y: wpt[1], z, yaw: 0 };
            goalDragging = true;
            return;
          }
        }
        dragging = true;
        lastX = e.clientX;
        lastY = e.clientY;
      });
      window.addEventListener("mousemove", (e) => {
        if (goalDragging && state.system.nav.goalDrag) {
          const wpt = this.canvasToWorld(e.clientX, e.clientY);
          if (wpt) {
            const g = state.system.nav.goalDrag;
            const dx = wpt[0] - g.x, dy = wpt[1] - g.y;
            if (Math.hypot(dx, dy) > 0.08) g.yaw = Math.atan2(dy, dx);
          }
          return;
        }
        if (!dragging) return;
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        this.offsetX += (e.clientX - lastX) * dpr;
        this.offsetY += (e.clientY - lastY) * dpr;
        lastX = e.clientX;
        lastY = e.clientY;
      });
      window.addEventListener("mouseup", () => {
        if (goalDragging && state.system.nav.goalDrag) {
          const g = state.system.nav.goalDrag;
          state.system.nav.goalDrag = null;
          goalDragging = false;
          setGoalMode(false);
          sendServerAction("set_goal", { x: g.x, y: g.y, z: g.z, yaw: g.yaw });
          return;
        }
        dragging = false;
      });

      c.addEventListener("wheel", (e) => {
        e.preventDefault();
        const rect = c.getBoundingClientRect();
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        const mx = (e.clientX - rect.left) * dpr;
        const my = (e.clientY - rect.top) * dpr;
        const factor = e.deltaY > 0 ? 0.88 : 1.14;
        this.offsetX = mx - (mx - this.offsetX) * factor;
        this.offsetY = my - (my - this.offsetY) * factor;
        this.scale = Math.max(0.1, Math.min(50, this.scale * factor));
      }, { passive: false });

      // Touch pan, pinch zoom & double-tap fit
      let lastTouchDist = 0;
      let lastTapTime = 0;
      c.addEventListener("touchstart", (e) => {
        e.preventDefault();
        if (e.touches.length === 1) {
          const now = Date.now();
          if (now - lastTapTime < 280) {
            this.fitToView();
            lastTapTime = 0;
          } else {
            lastTapTime = now;
          }
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        } else if (e.touches.length === 2) {
          lastTapTime = 0;
          const t0 = e.touches[0], t1 = e.touches[1];
          lastTouchDist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
          lastX = (t0.clientX + t1.clientX) / 2;
          lastY = (t0.clientY + t1.clientY) / 2;
        }
      }, { passive: false });

      c.addEventListener("touchmove", (e) => {
        e.preventDefault();
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        if (e.touches.length === 1) {
          const dx = e.touches[0].clientX - lastX;
          const dy = e.touches[0].clientY - lastY;
          if (Math.hypot(dx, dy) > 4) lastTapTime = 0;
          this.offsetX += dx * dpr;
          this.offsetY += dy * dpr;
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        } else if (e.touches.length === 2) {
          const t0 = e.touches[0], t1 = e.touches[1];
          const dist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
          const cx = (t0.clientX + t1.clientX) / 2;
          const cy = (t0.clientY + t1.clientY) / 2;
          this.offsetX += (cx - lastX) * dpr;
          this.offsetY += (cy - lastY) * dpr;
          if (lastTouchDist > 0) {
            const rect = c.getBoundingClientRect();
            const mx = (cx - rect.left) * dpr;
            const my = (cy - rect.top) * dpr;
            const factor = dist / lastTouchDist;
            this.offsetX = mx - (mx - this.offsetX) * factor;
            this.offsetY = my - (my - this.offsetY) * factor;
            this.scale = Math.max(0.1, Math.min(50, this.scale * factor));
          }
          lastTouchDist = dist;
          lastX = cx;
          lastY = cy;
        }
      }, { passive: false });

      c.addEventListener("touchend", (e) => {
        if (e.touches.length === 1) {
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        }
        lastTouchDist = 0;
      });
    }
  }

  // =========================================================================
  // 6. Initialize Scenes & Top Bar UI
  // =========================================================================
  const globalScene     = new SlamScene3D(document.getElementById("canvas-global"), "global");
  const localScene      = new SlamScene3D(document.getElementById("canvas-local"), "local");
  const grid2d          = new GridMap2D(document.getElementById("canvas-grid2d"));
  const savedMapScene3D = new SlamScene3D(document.getElementById("canvas-map-3d"), "preview");
  const savedMapGrid2D  = new GridMap2D(document.getElementById("canvas-map-2d"), { isPreview: true, infoElId: null });

  function buildViewTabs() {
    const nav = document.getElementById("view-tabs");
    nav.innerHTML = "";
    for (const tab of VIEW_TABS) {
      const btn = document.createElement("button");
      btn.className = "view-tab" + (tab.id === state.activeTab ? " active" : "");
      btn.dataset.tabId = tab.id;
      btn.textContent = tab.label;
      btn.addEventListener("click", () => switchTab(tab.id));
      nav.appendChild(btn);
    }
  }

  function switchTab(tabId) {
    const tab = VIEW_TABS.find((t) => t.id === tabId);
    if (!tab) return;
    state.activeTab = tabId;

    document.querySelectorAll(".view-tab").forEach((el) => {
      el.classList.toggle("active", el.dataset.tabId === tabId);
    });
    document.querySelectorAll(".view-pane").forEach((el) => {
      el.classList.toggle("active", el.id === tab.pane);
    });
    if (tab.layout) {
      document.getElementById("viewport-grid").dataset.layout = tab.layout;
    }
    if (tab.id === "logs") {
      document.getElementById("log-drawer").classList.remove("open");
      refreshClientButtons();
      renderLogsFull();
    } else if (tab.id === "manage") {
      document.getElementById("log-drawer").classList.remove("open");
      refreshClientButtons();
      activateManageSubtab(state.system.manageSubtab);
    }
    resizeAllCanvases();
  }

  function buildClientButtons() {
    const box = document.getElementById("client-actions");
    box.innerHTML = "";
    for (const def of CLIENT_TOP_BUTTONS) {
      const btn = document.createElement("button");
      btn.id = def.id;
      btn.className = "tab-action-btn" + (def.style ? " " + def.style : "");
      btn.textContent = def.label();
      btn.addEventListener("click", def.onClick);
      box.appendChild(btn);
    }
    refreshClientButtons();
  }

  function refreshClientButtons() {
    for (const def of CLIENT_TOP_BUTTONS) {
      const btn = document.getElementById(def.id);
      if (!btn) continue;
      btn.textContent = def.label();
      if (def.isActive) {
        btn.classList.toggle("active", Boolean(def.isActive()));
      }
    }
  }

  function buildServerActionButtons(actions) {
    // group === "system" は専用の上部タブコントロール (SLAM / Rosbag / Shutdown) で扱う
    state.serverActions = (actions || []).filter((a) => a.group !== "system");
    const box = document.getElementById("server-actions");
    box.innerHTML = "";
    for (const act of state.serverActions) {
      const btn = document.createElement("button");
      btn.className = "tab-action-btn" + (act.style && act.style !== "default" ? " " + act.style : "");
      btn.dataset.actionId = act.id;
      btn.textContent = act.label;
      btn.addEventListener("click", () => {
        btn.disabled = true;
        sendServerAction(act.id, {});
        setTimeout(() => { btn.disabled = false; }, 10000);
      });
      box.appendChild(btn);
    }
  }

  function setFollowMode(mode) {
    state.followMode = mode;
    document.getElementById("ctrl-follow").value = mode;
    refreshClientButtons();
  }

  function resizeAllCanvases() {
    globalScene.resize();
    localScene.resize();
    grid2d.resize();
    savedMapScene3D.resize();
    savedMapGrid2D.resize();
  }

  window.addEventListener("resize", resizeAllCanvases);
  window.addEventListener("orientationchange", () => setTimeout(resizeAllCanvases, 150));
  if (window.visualViewport) {
    window.visualViewport.addEventListener("resize", () => requestAnimationFrame(resizeAllCanvases));
  }

  // Allow horizontal scrolling with mouse wheel on top tab / action bars when buttons overflow
  for (const el of document.querySelectorAll(".topbar, .action-strip, .tab-strip")) {
    el.addEventListener("wheel", (e) => {
      if (Math.abs(e.deltaY) > Math.abs(e.deltaX) && el.scrollWidth > el.clientWidth) {
        e.preventDefault();
        el.scrollLeft += e.deltaY;
      }
    }, { passive: false });
  }

  // Mobile Telemetry HUD compact toggle & Floating Quick Camera Controls
  document.getElementById("hud-telemetry").addEventListener("click", () => {
    document.getElementById("hud-telemetry").classList.toggle("compact");
  });

  function applyZoomToActiveScenes(factor) {
    if (state.activeTab === "local") {
      localScene._zoom(factor);
    } else if (state.activeTab === "split") {
      globalScene._zoom(factor);
      localScene._zoom(factor);
    } else {
      globalScene._zoom(factor);
    }
  }

  document.getElementById("btn-fab-zoom-in").addEventListener("click", () => applyZoomToActiveScenes(0.78));
  document.getElementById("btn-fab-zoom-out").addEventListener("click", () => applyZoomToActiveScenes(1.28));
  document.getElementById("btn-fab-recenter").addEventListener("click", () => {
    globalScene.resetCamera(state.robotPos);
    localScene.resetCamera(state.robotPos);
  });

  // =========================================================================
  // 7. Control Panel & Log UI Bindings
  // =========================================================================
  document.getElementById("btn-close-controls").addEventListener("click", () => {
    document.getElementById("controls-panel").classList.add("hidden");
    refreshClientButtons();
  });

  document.getElementById("ctrl-follow").addEventListener("change", (e) => setFollowMode(e.target.value));
  document.getElementById("ctrl-camera").addEventListener("change", (e) => {
    state.cameraMode = e.target.value;
  });

  document.getElementById("ctrl-point-size").addEventListener("input", (e) => {
    state.pointSize = parseFloat(e.target.value);
    document.getElementById("val-point-size").textContent = state.pointSize.toFixed(1);
  });

  function syncZRange() {
    const zMin = parseFloat(document.getElementById("ctrl-z-min").value);
    const zMax = parseFloat(document.getElementById("ctrl-z-max").value);
    if (Number.isFinite(zMin) && Number.isFinite(zMax) && zMax > zMin) {
      state.zMin = zMin;
      state.zMax = zMax;
      document.getElementById("val-z-range").textContent = `${zMin.toFixed(1)} ~ ${zMax.toFixed(1)}`;
    }
  }
  document.getElementById("ctrl-z-min").addEventListener("change", syncZRange);
  document.getElementById("ctrl-z-max").addEventListener("change", syncZRange);

  const layerMap = [
    ["layer-global",  "global"],
    ["layer-local",   "local"],
    ["layer-current", "current"],
    ["layer-path",    "path"],
    ["layer-grid2d",  "grid2d"],
    ["layer-floor",   "floor"],
    ["layer-axes",    "axes"],
  ];
  for (const [elId, key] of layerMap) {
    document.getElementById(elId).addEventListener("change", (e) => {
      state.layers[key] = e.target.checked;
    });
  }

  document.getElementById("layer-jsk").addEventListener("change", (e) => {
    document.getElementById("jsk-overlay").classList.toggle("hidden", !e.target.checked);
  });

  document.getElementById("layer-sensors").addEventListener("change", (e) => {
    document.getElementById("sensor-status-pill").classList.toggle("hidden", !e.target.checked);
  });

  document.getElementById("sensor-status-pill").addEventListener("click", (e) => {
    e.stopPropagation();
    state.system.manageSubtab = "sensors";
    switchTab("manage");
  });

  document.getElementById("jsk-overlay").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-sysmon", "btn-sysmon-panel", () => {
      updateSysmonUi();
      requestAnimationFrame(renderSysmonChart);
    });
  });

  document.getElementById("btn-grid-fit").addEventListener("click", () => grid2d.fitToView());

  // Logs controls
  document.querySelectorAll("#log-filters-full .filter-chip").forEach((chip) => {
    chip.addEventListener("click", () => {
      state.logFilterLevel = chip.dataset.level;
      document.querySelectorAll("#log-filters-full .filter-chip").forEach((c) => c.classList.toggle("active", c === chip));
      renderLogsFull();
    });
  });

  document.getElementById("log-search").addEventListener("input", (e) => {
    state.logSearch = e.target.value.toLowerCase();
    renderLogsFull();
  });

  function clearLogs() {
    state.logs = [];
    document.getElementById("log-list-full").innerHTML = "";
    document.getElementById("log-list-drawer").innerHTML = "";
  }
  document.getElementById("btn-log-clear").addEventListener("click", clearLogs);
  document.getElementById("btn-drawer-clear").addEventListener("click", clearLogs);
  document.getElementById("btn-drawer-close").addEventListener("click", () => {
    document.getElementById("log-drawer").classList.remove("open");
    refreshClientButtons();
    resizeAllCanvases();
  });

  function formatLogElement(entry) {
    const div = document.createElement("div");
    div.className = "log-line " + (entry.level || "INFO");
    div.textContent = `[${entry.level}] [${entry.node}] ${entry.msg}`;
    return div;
  }

  function matchesLogFilter(entry) {
    if (state.logFilterLevel !== "ALL") {
      if (state.logFilterLevel === "ERROR") {
        if (entry.level !== "ERROR" && entry.level !== "FATAL") return false;
      } else if (entry.level !== state.logFilterLevel) {
        return false;
      }
    }
    if (state.logSearch) {
      const hay = `${entry.level} ${entry.node} ${entry.msg}`.toLowerCase();
      if (!hay.includes(state.logSearch)) return false;
    }
    return true;
  }

  function appendLog(entry) {
    state.logs.push(entry);
    if (state.logs.length > 1000) state.logs.shift();

    const fullBox = document.getElementById("log-list-full");
    if (matchesLogFilter(entry)) {
      fullBox.appendChild(formatLogElement(entry));
      if (fullBox.childElementCount > 1000) fullBox.removeChild(fullBox.firstChild);
      if (document.getElementById("log-autoscroll").checked) {
        fullBox.scrollTop = fullBox.scrollHeight;
      }
    }

    const drawerBox = document.getElementById("log-list-drawer");
    drawerBox.appendChild(formatLogElement(entry));
    if (drawerBox.childElementCount > 300) drawerBox.removeChild(drawerBox.firstChild);
    drawerBox.scrollTop = drawerBox.scrollHeight;
  }

  function renderLogsFull() {
    const fullBox = document.getElementById("log-list-full");
    fullBox.innerHTML = "";
    const frag = document.createDocumentFragment();
    for (const entry of state.logs) {
      if (matchesLogFilter(entry)) frag.appendChild(formatLogElement(entry));
    }
    fullBox.appendChild(frag);
    if (document.getElementById("log-autoscroll").checked) {
      fullBox.scrollTop = fullBox.scrollHeight;
    }
  }

  function showToast(message, kind = "info") {
    const container = document.getElementById("toast-container");
    const el = document.createElement("div");
    el.className = "toast " + kind;
    el.textContent = message;
    container.appendChild(el);
    setTimeout(() => {
      el.style.opacity = "0";
      el.style.transition = "opacity 0.3s";
      setTimeout(() => el.remove(), 300);
    }, 4500);
  }

  // =========================================================================
  // 8. WebSocket Binary + JSON Client with Auto-Reconnect
  // =========================================================================
  let ws = null;
  let reconnectTimer = null;

  function setConnStatus(status) {
    const dot = document.getElementById("conn-dot");
    const label = document.getElementById("conn-label");
    dot.className = "status-dot " + status;
    if (status === "connected") {
      label.textContent = `${location.host}`;
    } else if (status === "disconnected") {
      label.textContent = "Reconnecting...";
    } else {
      label.textContent = "Connecting...";
    }
  }

  function sendServerAction(id, payload = {}) {
    if (!ws || ws.readyState !== WebSocket.OPEN) {
      showToast("Not connected to server.", "error");
      return;
    }
    // Flatten payload alongside type & id so C++ JSON field extractors read them cleanly
    ws.send(JSON.stringify(Object.assign({ type: "action", id }, payload)));
  }

  function decodeOccupancyGridFrame(buf) {
    if (buf.byteLength < 28) return null;
    const view = new DataView(buf);
    const width = view.getUint32(4, true);
    const height = view.getUint32(8, true);
    const resolution = view.getFloat32(12, true);
    const originX = view.getFloat32(16, true);
    const originY = view.getFloat32(20, true);
    const originZ = view.getFloat32(24, true);
    const cellCount = width * height;
    if (width === 0 || height === 0 || buf.byteLength < 28 + cellCount) return null;

    const cells = new Int8Array(buf, 28, cellCount);
    const rgba = new Uint8Array(cellCount * 4);
    for (let i = 0; i < cellCount; i++) {
      const val = cells[i];
      let c = 127, a = 180;
      if (val === -1) {
        c = 90; a = 90;
      } else if (val === 0) {
        c = 235; a = 210;
      } else if (val >= 100) {
        c = 10; a = 255;
      } else {
        c = Math.max(0, Math.min(255, 255 - Math.floor((val * 255) / 100)));
        a = 230;
      }
      const o = i * 4;
      rgba[o] = c; rgba[o + 1] = c; rgba[o + 2] = c; rgba[o + 3] = a;
    }
    return { meta: { width, height, resolution, originX, originY, originZ }, rgba };
  }

  function handleBinaryFrame(buf) {
    if (buf.byteLength < 8) return;
    const view = new DataView(buf);
    const msgType = view.getUint8(0);

    if (msgType === BIN_TYPE.GRID_MAP) {
      const decoded = decodeOccupancyGridFrame(buf);
      if (!decoded) return;
      state.gridMeta = decoded.meta;
      globalScene.uploadGridTexture(decoded.meta, decoded.rgba);
      grid2d.updateMap(decoded.meta, decoded.rgba);
      return;
    }

    const count = view.getUint32(4, true);
    if (buf.byteLength < 8 + count * 12) return;
    const floats = new Float32Array(buf, 8, count * 3);

    switch (msgType) {
      case BIN_TYPE.GLOBAL_MAP:
        state.counts.global = count;
        globalScene.uploadFloat32("global", floats, count);
        break;
      case BIN_TYPE.LOCAL_MAP:
        state.counts.local = count;
        globalScene.uploadFloat32("local", floats, count);
        localScene.uploadFloat32("local", floats, count);
        break;
      case BIN_TYPE.CURRENT_CLOUD:
        state.counts.current = count;
        globalScene.uploadFloat32("current", floats, count);
        localScene.uploadFloat32("current", floats, count);
        break;
      case BIN_TYPE.PATH:
        state.counts.path = count;
        state.pathData = new Float32Array(floats);
        globalScene.uploadFloat32("path", floats, count);
        break;
    }
  }

  function handleTextFrame(text) {
    let msg;
    try {
      msg = JSON.parse(text);
    } catch {
      return;
    }

    switch (msg.type) {
      case "actions":
        buildServerActionButtons(msg.actions);
        break;
      case "system_state":
        handleSystemState(msg);
        break;
      case "launch_conflict":
        if (msg.conflict) state.system.conflict = msg.conflict;
        openConflictModal(msg.target_launch || document.getElementById("slam-launch-select").value || "", state.system.conflict);
        updateSlamUi();
        break;
      case "rosbag_list":
        handleRosbagList(msg);
        break;
      case "map_list":
        handleMapList(msg);
        break;
      case "diagnostics":
        handleDiagnostics(msg);
        break;
      case "config_list":
        handleConfigList(msg);
        break;
      case "config_data":
        handleConfigData(msg);
        break;
      case "viewer_reset":
        clearViewerDisplay();
        break;
      case "pose":
        state.hasPose = Boolean(msg.has_pose);
        state.hasOdom = Boolean(msg.has_odom);
        state.tfSource = msg.source || "waiting...";
        if (Array.isArray(msg.map_pose) && msg.map_pose.length === 16) {
          state.mapPose = new Float32Array(msg.map_pose);
          state.robotPos = [state.mapPose[12], state.mapPose[13], state.mapPose[14]];
          state.robotYaw = Math.atan2(state.mapPose[1], state.mapPose[0]);
        }
        if (Array.isArray(msg.odom_pose) && msg.odom_pose.length === 16) {
          state.odomPose = new Float32Array(msg.odom_pose);
        }
        if (msg.counts) {
          state.counts = msg.counts;
        }
        if (typeof msg.clients === "number") {
          state.clients = msg.clients;
        }
        if ("goal" in msg) {
          state.system.nav.goal = Array.isArray(msg.goal) ? msg.goal : null;
        }
        if (typeof msg.ems === "boolean" && msg.ems !== state.system.nav.ems) {
          state.system.nav.ems = msg.ems;
          updateNavBridgeUi();
        }
        if (typeof msg.twist_mode === "string" && msg.twist_mode !== state.system.nav.twist_mode) {
          state.system.nav.twist_mode = msg.twist_mode;
          updateNavBridgeUi();
        }
        updateTelemetryHud();
        break;
      case "log":
        appendLog(msg);
        break;
      case "log_history":
        clearLogs();
        if (Array.isArray(msg.logs)) {
          for (const e of msg.logs) appendLog(e);
        }
        break;
      case "action_result": {
        const btn = document.querySelector(`[data-action-id="${msg.id}"]`);
        if (btn) btn.disabled = false;
        if (msg.id === "slam_start" || msg.id === "slam_stop" || msg.id === "stop_peer_launch") {
          const stopOnlyBtn = document.getElementById("btn-conflict-stop-only");
          const stopStartBtn = document.getElementById("btn-conflict-stop-start");
          const stopPeerBtn = document.getElementById("btn-slam-stop-peer");
          const lockStopBtn = document.getElementById("btn-lock-stop-peer");
          if (stopOnlyBtn) stopOnlyBtn.disabled = false;
          if (stopStartBtn) stopStartBtn.disabled = false;
          if (stopPeerBtn) stopPeerBtn.disabled = false;
          if (lockStopBtn) lockStopBtn.disabled = false;
          if (msg.success) closeConflictModal();
          updateSlamUi();
        } else if (msg.id === "manual_twist") {
          break;
        } else if (msg.id === "rosbag_start" || msg.id === "rosbag_stop") {
          updateRosbagUi();
        } else if (msg.id === "system_shutdown") {
          document.getElementById("btn-shutdown-confirm").disabled = false;
          if (msg.success) closeShutdownModal();
        } else if (msg.id === "rosbag_delete") {
          document.getElementById("btn-delbag-confirm").disabled = false;
          closeDeleteBagsModal();
        } else if (msg.id === "map_delete") {
          document.getElementById("btn-delmap-confirm").disabled = false;
          closeDeleteMapsModal();
        } else if (msg.id === "config_save_params" || msg.id === "config_save_raw") {
          updateCfgSaveButtons();
        }
        // Refresh actions don't need noisy toasts unless explicitly triggered or failed
        if ((msg.id === "refresh_topics" || msg.id === "rosbag_list" || msg.id === "map_list" || msg.id === "config_read" || msg.id === "diagnostics_clear") && msg.success) {
          break;
        }
        if (msg.id === "config_list" && msg.success && !state.system.cfgMgr.showListToast) {
          break;
        }
        if (msg.id === "config_list") state.system.cfgMgr.showListToast = false;
        if (msg.id === "refresh_launch_files" && msg.success && !state.system.showLaunchToast) {
          break;
        }
        state.system.showLaunchToast = false;
        if (!msg.success && msg.message && msg.message.startsWith("Unknown action:")) {
          showToast(msg.message + " (web_viewer を再ビルド・再起動してください)", "error");
          break;
        }
        showToast(msg.message || (msg.success ? "Action succeeded" : "Action failed"), msg.success ? "success" : "error");
        break;
      }
    }
  }

  function clearViewerDisplay() {
    globalScene.clearAll();
    localScene.clearAll();
    grid2d.clear();

    state.hasPose = false;
    state.hasOdom = false;
    state.mapPose = identityMat4();
    state.odomPose = identityMat4();
    state.robotPos = [0, 0, 0];
    state.robotYaw = 0;
    state.tfSource = "waiting...";
    state.counts = { global: 0, local: 0, current: 0, path: 0 };
    state.pathData = null;
    state.gridMeta = null;

    globalScene.resetCamera([0, 0, 0]);
    localScene.resetCamera([0, 0, 0]);
    clearLogs();
    updateTelemetryHud();
  }

  // =========================================================================
  // 8.5 SLAM Launcher, Rosbag Recorder & Shutdown Confirmation UI
  // =========================================================================
  function formatDuration(sec) {
    const s = Math.max(0, Math.floor(sec || 0));
    const mm = String(Math.floor(s / 60)).padStart(2, "0");
    const ss = String(s % 60).padStart(2, "0");
    return `${mm}:${ss}`;
  }

  function isHeavyTopic(name, type) {
    const n = (name || "").toLowerCase();
    const t = (type || "").toLowerCase();
    if (n === "/map" || n.endsWith("/map")) return true;
    if (n.includes("global_map") || n.includes("local_map")) return true;
    if (n.includes("optimized_path") || n.includes("marker")) return true;
    if (n === "/rosout" || n === "/parameter_events" || n === "/web_viewer/registry") return true;
    if (t.includes("occupancygrid") || t.includes("markerarray")) return true;
    return false;
  }

  function togglePopover(popoverId, btnId, onOpen) {
    const pop = document.getElementById(popoverId);
    const willOpen = pop.classList.contains("hidden");
    closeAllPopovers();
    if (willOpen) {
      if (window.innerWidth <= 768) {
        document.getElementById("controls-panel").classList.add("hidden");
        refreshClientButtons();
      }
      pop.classList.remove("hidden");
      const btn = document.getElementById(btnId);
      if (btn) {
        btn.classList.add("active");
        if (btn.hasAttribute("aria-expanded")) btn.setAttribute("aria-expanded", "true");
      }
      if (onOpen) onOpen();
    }
  }

  function closeAllPopovers() {
    document.querySelectorAll(".top-popover").forEach((el) => el.classList.add("hidden"));
    document.getElementById("btn-slam-panel").classList.remove("active");
    document.getElementById("btn-rosbag-panel").classList.remove("active");
    document.getElementById("btn-sysmon-panel").classList.remove("active");
    const plugBtn = document.getElementById("btn-plugins-panel");
    if (plugBtn) {
      plugBtn.classList.remove("active");
      plugBtn.setAttribute("aria-expanded", "false");
    }
    const swBtn = document.getElementById("btn-viewer-switcher");
    if (swBtn) {
      swBtn.classList.remove("active");
      swBtn.setAttribute("aria-expanded", "false");
    }
  }

  // =========================================================================
  // 8.2 Viewer Switcher Dropdown (simple_slam <-> mpc_navigation)
  // =========================================================================
  const CURRENT_VIEWER_ID = "simple_slam";
  const DEFAULT_VIEWERS = [
    { id: "simple_slam",         label: "simple_slam",         description: "SLAM / Mapping",             defaultPort: 8080 },
    { id: "mpc_navigation",      label: "mpc_navigation",      description: "Navigation / MPC",           defaultPort: 8081 },
    { id: "simple_localization", label: "simple_localization", description: "Localization / Initial Pose", defaultPort: 8082 },
  ];

  function buildViewerUrl(port) {
    const proto = location.protocol === "https:" ? "https:" : "http:";
    const rawHost = location.hostname || "localhost";
    const host = rawHost.includes(":") && !rawHost.startsWith("[") ? `[${rawHost}]` : rawHost;
    return `${proto}//${host}:${port}/`;
  }

  function getViewerEntries() {
    const vw = state.system.viewers;
    const entries = [];
    const seen = new Set();

    const makeEntry = (id, defLabel, defDesc, defPort) => {
      const ros = vw.rosPeers.get(id);
      const probe = vw.probeState.get(id);
      const isCurrent = id === CURRENT_VIEWER_ID;
      const curPort = Number(location.port) || defPort;
      const port = isCurrent
        ? ((ros && ros.port) || curPort)
        : ((ros && ros.port) || (probe && probe.port) || defPort);
      let status = "offline";
      if (isCurrent || (ros && ros.online)) {
        status = "online";
      } else if (probe && probe.status) {
        status = probe.status;
      }
      return {
        id,
        label: (ros && ros.label) || defLabel || id,
        description: (ros && ros.description) || defDesc || "Web Viewer",
        port,
        current: isCurrent,
        status,
        rosConfirmed: Boolean(ros && ros.online),
        launchRunning: Boolean(ros && ros.launch_running),
        launchFile: (ros && ros.launch_file) || "",
      };
    };

    for (const def of DEFAULT_VIEWERS) {
      seen.add(def.id);
      entries.push(makeEntry(def.id, def.label, def.description, def.defaultPort));
    }
    for (const [id, ros] of vw.rosPeers.entries()) {
      if (seen.has(id)) continue;
      seen.add(id);
      entries.push(makeEntry(id, ros.label, ros.description, ros.port || 8080));
    }
    return entries;
  }

  async function probeViewerHealth(port, timeoutMs = 1000) {
    const ctrl = new AbortController();
    const timer = setTimeout(() => ctrl.abort(), timeoutMs);
    try {
      const res = await fetch(`${buildViewerUrl(port)}api/health`, {
        method: "GET",
        cache: "no-store",
        signal: ctrl.signal,
      });
      if (!res.ok) return { ok: false };
      let data = null;
      try { data = await res.json(); } catch (_) {}
      return { ok: true, data };
    } catch (_) {
      return { ok: false };
    } finally {
      clearTimeout(timer);
    }
  }

  function probePeerViewers() {
    const vw = state.system.viewers;
    const seq = ++vw.probeSeq;
    const entries = getViewerEntries();
    const targets = entries.filter((e) => !e.current && !e.rosConfirmed);
    if (targets.length === 0) {
      renderViewerSwitcher();
      return;
    }
    for (const t of targets) {
      vw.probeState.set(t.id, { status: "checking", port: t.port });
    }
    renderViewerSwitcher();

    for (const t of targets) {
      probeViewerHealth(t.port, 1000).then((res) => {
        if (vw.probeSeq !== seq) return;
        vw.probeState.set(t.id, {
          status: res.ok ? "online" : "offline",
          port: (res.ok && res.data && Number(res.data.port)) || t.port,
        });
        renderViewerSwitcher();
      });
    }
  }

  function positionViewerSwitcher() {
    const btn = document.getElementById("btn-viewer-switcher");
    const pop = document.getElementById("popover-viewer-switcher");
    if (!btn || !pop) return;
    const rect = btn.getBoundingClientRect();
    const popW = Math.min(276, window.innerWidth - 20);
    const left = Math.max(10, Math.min(rect.left, window.innerWidth - popW - 10));
    pop.style.left = `${Math.round(left)}px`;
  }

  function renderViewerSwitcher() {
    const listEl = document.getElementById("viewer-switcher-list");
    if (!listEl) return;
    const entries = getViewerEntries();
    listEl.innerHTML = "";

    for (const v of entries) {
      const url = buildViewerUrl(v.port);
      const isSlamRun = (v.id === "simple_slam") && (v.launchRunning || state.system.activeMode === "slam");
      const isLocRun = (v.id === "simple_localization") && (v.launchRunning || state.system.activeMode === "localization");
      const row = document.createElement("div");
      row.className = "viewer-item"
        + (v.current ? " current" : "")
        + (v.status === "offline" ? " offline" : "")
        + (isSlamRun ? " running-slam" : "")
        + (isLocRun ? " running-loc" : "");

      const mainBtn = document.createElement("button");
      mainBtn.type = "button";
      mainBtn.className = "viewer-item-main";
      mainBtn.setAttribute("role", "menuitem");

      const dot = document.createElement("span");
      dot.className = "mini-dot" + (v.status === "online" ? " running" : "");

      const info = document.createElement("div");
      info.className = "viewer-item-info";

      const head = document.createElement("div");
      head.className = "viewer-item-head";

      const name = document.createElement("span");
      name.className = "viewer-item-name";
      name.textContent = v.label;

      head.appendChild(name);

      if (isSlamRun) {
        const runBadge = document.createElement("span");
        runBadge.className = "viewer-badge running-slam";
        runBadge.textContent = "実行中";
        head.appendChild(runBadge);
      } else if (isLocRun) {
        const runBadge = document.createElement("span");
        runBadge.className = "viewer-badge running-loc";
        runBadge.textContent = "実行中";
        head.appendChild(runBadge);
      }

      const badge = document.createElement("span");
      if (v.current) {
        badge.className = "viewer-badge current";
        badge.textContent = "Current";
      } else if (v.status === "online") {
        badge.className = "viewer-badge online";
        badge.textContent = "Online";
      } else if (v.status === "checking") {
        badge.className = "viewer-badge";
        badge.textContent = "Checking...";
      } else {
        badge.className = "viewer-badge";
        badge.textContent = "Offline";
      }

      head.appendChild(badge);

      const meta = document.createElement("div");
      meta.className = "viewer-item-meta";
      meta.textContent = `${v.description} • :${v.port}` + ((isSlamRun || isLocRun) && v.launchFile ? ` • ${v.launchFile}` : "");

      info.appendChild(head);
      info.appendChild(meta);
      mainBtn.appendChild(dot);
      mainBtn.appendChild(info);

      mainBtn.addEventListener("click", async () => {
        if (v.current) {
          closeAllPopovers();
          return;
        }
        if (v.status === "online") {
          window.location.href = url;
          return;
        }
        const res = await probeViewerHealth(v.port, 900);
        if (res.ok) {
          window.location.href = url;
        } else {
          state.system.viewers.probeState.set(v.id, { status: "offline", port: v.port });
          renderViewerSwitcher();
          showToast(`${v.label} (:${v.port}) に接続できません。起動を確認するか、右の ↗ から開いてください。`, "error");
        }
      });

      row.appendChild(mainBtn);

      if (v.current) {
        const chk = document.createElement("span");
        chk.className = "viewer-item-check";
        chk.setAttribute("aria-hidden", "true");
        chk.textContent = "✓";
        row.appendChild(chk);
      } else {
        const ext = document.createElement("a");
        ext.className = "viewer-item-newtab";
        ext.href = url;
        ext.target = "_blank";
        ext.rel = "noopener noreferrer";
        ext.title = `Open ${v.label} in new tab`;
        ext.textContent = "↗";
        ext.addEventListener("click", (ev) => {
          ev.stopPropagation();
          closeAllPopovers();
        });
        row.appendChild(ext);
      }

      listEl.appendChild(row);
    }
  }

  function handleSystemState(msg) {
    // 0. Launch directory display
    if (!state.system.launchDirInitialized && typeof msg.launch_dir === "string") {
      const savedLaunchDir = localStorage.getItem("simple_slam_launch_dir");
      const dirInput = document.getElementById("slam-launch-dir-input");
      if (savedLaunchDir) {
        dirInput.value = savedLaunchDir;
        sendServerAction("refresh_launch_files", { launch_dir: savedLaunchDir });
      } else {
        dirInput.value = msg.launch_dir || "";
      }
      state.system.launchDirInitialized = true;
    }

    // 1. Launch files (rebuild dropdown only when list changes)
    if (typeof msg.default_launch_file === "string") {
      state.system.defaultLaunchFile = msg.default_launch_file;
    }
    const files = Array.isArray(msg.launch_files) ? msg.launch_files : [];
    const launchSig = files.map((f) => f.name).join("|") + "::" + state.system.defaultLaunchFile;
    if (launchSig !== state.system.launchSig) {
      state.system.launchFiles = files;
      state.system.launchSig = launchSig;
      renderLaunchDropdown();
    }

    // 2. SLAM status, Peer conflict status, & Optional mpc_navigation bridge status
    if (msg.slam) {
      state.system.slam = msg.slam;
    }
    if (msg.conflict) {
      state.system.conflict = msg.conflict;
    }
    if (typeof msg.active_mode === "string") {
      state.system.activeMode = msg.active_mode;
    } else {
      state.system.activeMode = state.system.slam.running ? "slam" : (state.system.conflict.active ? "localization" : "none");
    }
    updateActiveModeBadge();
    if (msg.nav) {
      state.system.nav.available = Boolean(msg.nav.available);
      state.system.nav.can_manual = Boolean(msg.nav.can_manual);
      state.system.nav.can_goal = Boolean(msg.nav.can_goal);
      state.system.nav.twist_mode = msg.nav.twist_mode || state.system.nav.twist_mode;
      state.system.nav.ems = Boolean(msg.nav.ems);
      if (typeof msg.nav.max_vx === "number") state.system.nav.max_vx = msg.nav.max_vx;
      if (typeof msg.nav.max_vy === "number") state.system.nav.max_vy = msg.nav.max_vy;
      if (typeof msg.nav.max_w === "number") state.system.nav.max_w = msg.nav.max_w;
      if (typeof msg.nav.holonomic === "boolean") state.system.nav.holonomic = msg.nav.holonomic;
    }
    if (msg.explorer) {
      state.system.explorer.available = Boolean(msg.explorer.available);
      state.system.explorer.state = msg.explorer.state || "idle";
    }
    updateSlamUi();
    updateNavBridgeUi();
    updateExplorerUi();

    // 3. Rosbag status
    if (msg.rosbag) {
      state.system.rosbag = msg.rosbag;
      if (!state.system.dirInitialized) {
        const savedDir = localStorage.getItem("simple_slam_rosbag_dir");
        const initDir = savedDir || msg.rosbag.default_dir || "~/rosbag";
        document.getElementById("bag-dir-input").value = initDir;
        document.getElementById("bagmgr-dir-input").value = initDir;
        state.system.bagMgr.dir = initDir;
        state.system.dirInitialized = true;
      }
    }

    // 3.5 Saved Map default dir
    if (msg.maps && !state.system.mapMgr.dirInitialized) {
      const savedMapDir = localStorage.getItem("simple_slam_map_dir");
      const initMapDir = savedMapDir || msg.maps.default_dir || "~/map";
      const mapDirInput = document.getElementById("mapmgr-dir-input");
      if (mapDirInput) mapDirInput.value = initMapDir;
      state.system.mapMgr.dir = initMapDir;
      state.system.mapMgr.dirInitialized = true;
    }

    // 4. Active ROS 2 Topics
    const topics = Array.isArray(msg.topics) ? msg.topics : [];
    const topicSig = topics.map((t) => `${t.name}:${t.type}`).join("|");
    if (topicSig !== state.system.topicSig) {
      state.system.topics = topics;
      state.system.topicSig = topicSig;
      for (const t of topics) {
        if (!state.system.knownTopics.has(t.name)) {
          state.system.knownTopics.add(t.name);
          if (!isHeavyTopic(t.name, t.type)) {
            state.system.selectedTopics.add(t.name);
          }
        }
      }
      renderTopicList();
    }
    updateRosbagUi();

    // 5. System Resource Metrics (CPU / Memory / Temp / Disk)
    if (msg.metrics) {
      state.system.metrics = msg.metrics;
      state.system.cpuHistory.push(Number(msg.metrics.cpu) || 0);
      state.system.memHistory.push(Number(msg.metrics.mem_pct) || 0);
      if (state.system.cpuHistory.length > 60) state.system.cpuHistory.shift();
      if (state.system.memHistory.length > 60) state.system.memHistory.shift();
      updateSysmonUi();
    }

    // 6. Discovered sibling Web Viewers (via ROS 2 /web_viewer/registry)
    if (Array.isArray(msg.viewers)) {
      const map = new Map();
      for (const v of msg.viewers) {
        if (v && v.id) map.set(v.id, v);
      }
      state.system.viewers.rosPeers = map;
      const pop = document.getElementById("popover-viewer-switcher");
      if (pop && !pop.classList.contains("hidden")) {
        renderViewerSwitcher();
      }
    }
  }

  function renderLaunchDropdown() {
    const sel = document.getElementById("slam-launch-select");
    const serverDefault = state.system.defaultLaunchFile || "";
    const prev = sel.value || serverDefault || localStorage.getItem("simple_slam_launch_file") || "";
    sel.innerHTML = "";
    if (state.system.launchFiles.length === 0) {
      const opt = document.createElement("option");
      opt.value = "";
      opt.textContent = "(No launch files found)";
      sel.appendChild(opt);
      return;
    }
    let matchedPrev = false;
    for (const f of state.system.launchFiles) {
      const opt = document.createElement("option");
      opt.value = f.name;
      opt.textContent = f.name;
      if (f.name === prev) matchedPrev = true;
      sel.appendChild(opt);
    }
    if (matchedPrev) {
      sel.value = prev;
    } else if (serverDefault && state.system.launchFiles.some((f) => f.name === serverDefault)) {
      sel.value = serverDefault;
    } else {
      const preferred = state.system.launchFiles.find((f) => f.name.includes("no_viewer"));
      if (preferred) sel.value = preferred.name;
    }
  }

  function openConflictModal(targetLaunch, conflict) {
    state.system.pendingLaunchFile = targetLaunch || "";
    const modal = document.getElementById("modal-launch-conflict");
    if (!modal) return;
    const warnEl = document.getElementById("conflict-warn-text");
    const detailEl = document.getElementById("conflict-detail-text");
    const peerName = (conflict && conflict.peer_label) || "simple_localization";
    const infoParts = [];
    if (conflict && conflict.launch_file) infoParts.push(`Launch: ${conflict.launch_file}`);
    if (conflict && Array.isArray(conflict.nodes) && conflict.nodes.length) infoParts.push(`Nodes: ${conflict.nodes.join(", ")}`);
    warnEl.textContent = `現在 ${peerName} が起動中です。SLAM と Localization は同時に起動できません。`;
    detailEl.textContent = infoParts.length
      ? `${infoParts.join(" / ")} — 先に停止してから SLAM を起動してください。`
      : `先に ${peerName} を停止してから SLAM を起動してください。`;
    modal.classList.remove("hidden");
  }

  function closeConflictModal() {
    const modal = document.getElementById("modal-launch-conflict");
    if (modal) modal.classList.add("hidden");
  }

  function updateActiveModeBadge() {
    const badge = document.getElementById("active-mode-badge");
    const lbl = document.getElementById("active-mode-label");
    if (!badge || !lbl) return;
    const mode = state.system.activeMode || "none";
    badge.className = "active-mode-badge " + (mode === "slam" ? "slam" : (mode === "localization" ? "localization" : "idle"));
    lbl.textContent = mode === "slam" ? "SLAM 実行中" : (mode === "localization" ? "Localization 実行中" : "待機中");
  }

  function updateSlamUi() {
    const slam = state.system.slam;
    const conflict = state.system.conflict || { active: false };
    const dotTop = document.getElementById("dot-slam");
    const dotBan = document.getElementById("dot-slam-banner");
    const lblTop = document.getElementById("label-slam-btn");
    const txtBan = document.getElementById("slam-status-text");
    const btnStart = document.getElementById("btn-slam-start");
    const btnStop = document.getElementById("btn-slam-stop");
    const sel = document.getElementById("slam-launch-select");
    const conflictBanner = document.getElementById("slam-conflict-banner");
    const conflictText = document.getElementById("slam-conflict-text");

    dotTop.className = "mini-dot" + (slam.running ? " running" : "");
    dotBan.className = "mini-dot" + (slam.running ? " running" : "");
    lblTop.textContent = slam.running ? `SLAM (${formatDuration(slam.uptime_sec)})` : "SLAM";
    txtBan.textContent = slam.running ? `RUNNING: ${slam.launch_file} (${formatDuration(slam.uptime_sec)})` : "IDLE";

    if (conflictBanner && conflictText) {
      if (conflict.active) {
        const extra = conflict.launch_file ? ` (${conflict.launch_file})` : (conflict.nodes && conflict.nodes.length ? ` (${conflict.nodes.join(", ")})` : "");
        conflictText.textContent = `⚠ simple_localization が起動中です${extra}。同時起動不可`;
        conflictBanner.classList.remove("hidden");
      } else {
        conflictBanner.classList.add("hidden");
      }
    }

    // Center full-workspace lock overlay when simple_localization is running
    const lockOverlay = document.getElementById("peer-lock-overlay");
    if (lockOverlay) {
      if (conflict.active) {
        const parts = [];
        if (conflict.launch_file) parts.push(`Launch: ${conflict.launch_file}`);
        if (Array.isArray(conflict.nodes) && conflict.nodes.length) parts.push(`Nodes: ${conflict.nodes.join(", ")}`);
        const detailEl = document.getElementById("peer-lock-detail");
        if (detailEl) detailEl.textContent = parts.join(" / ");
        lockOverlay.classList.remove("hidden");
      } else {
        lockOverlay.classList.add("hidden");
      }
    }
    document.querySelectorAll("#server-actions button").forEach((b) => {
      b.disabled = Boolean(conflict.active);
    });

    btnStart.disabled = slam.running || state.system.launchFiles.length === 0;
    btnStop.disabled = !slam.running;
    sel.disabled = slam.running;
  }

  function setGoalMode(enabled) {
    const nav = state.system.nav;
    const on = Boolean(enabled) && nav.available && nav.can_goal && !(state.system.conflict && state.system.conflict.active);
    nav.goalMode = on;
    if (!on) nav.goalDrag = null;
    const btn = document.getElementById("btn-set-goal-mode");
    const ban = document.getElementById("goal-mode-banner");
    if (btn) btn.classList.toggle("active", on);
    if (ban) ban.classList.toggle("hidden", !on);
    document.body.style.cursor = on ? "crosshair" : "";
  }

  function setJoystickOpen(open) {
    const nav = state.system.nav;
    const show = Boolean(open) && nav.available && nav.can_manual && !(state.system.conflict && state.system.conflict.active);
    nav.joystickOpen = show;
    const box = document.getElementById("joystick-overlay");
    if (box) box.classList.toggle("hidden", !show);
    if (!show) stopManualJoystick();
  }

  function stopManualJoystick() {
    const nav = state.system.nav;
    const wasActive = nav.joyActive || Math.abs(nav.joyVx) > 1e-4 || Math.abs(nav.joyW) > 1e-4;
    nav.joyVx = 0;
    nav.joyVy = 0;
    nav.joyW = 0;
    nav.joyActive = false;
    updateJoystickVisual(0, 0);
    if (wasActive && nav.available) {
      sendServerAction("manual_twist", { vx: 0, vy: 0, w: 0, stop: true });
    }
  }

  function updateJoystickVisual(nx, ny) {
    const knob = document.getElementById("joy-knob");
    const vec = document.getElementById("joy-vec");
    const rd = document.getElementById("joy-readout");
    const maxR = 54;
    const px = nx * maxR;
    const py = ny * maxR;
    if (knob) knob.style.transform = `translate(${px}px, ${py}px)`;
    if (vec) {
      const len = Math.hypot(px, py);
      const ang = Math.atan2(py, px) * (180 / Math.PI);
      vec.style.width = `${len}px`;
      vec.style.transform = `rotate(${ang}deg)`;
    }
    const nav = state.system.nav;
    if (rd) rd.textContent = `vx: ${nav.joyVx.toFixed(2)} m/s | w: ${nav.joyW.toFixed(2)} rad/s`;
  }

  function updateNavBridgeUi() {
    const nav = state.system.nav;
    const locked = Boolean(state.system.conflict && state.system.conflict.active);
    const showNav = nav.available && !locked;

    const topGroup = document.getElementById("nav-quick-actions");
    const twistOverlay = document.getElementById("twist-mode-overlay");
    const jskOverlay = document.getElementById("jsk-overlay");
    const estopBanner = document.getElementById("estop-banner");
    const btnGoal = document.getElementById("btn-set-goal-mode");
    const btnStopNav = document.getElementById("btn-stop-nav");

    if (topGroup) topGroup.classList.toggle("hidden", !showNav || !nav.can_goal);
    if (btnGoal) btnGoal.classList.toggle("hidden", !nav.can_goal);
    if (btnStopNav) btnStopNav.classList.toggle("hidden", !nav.can_goal);

    const showTwist = showNav && nav.can_manual;
    if (twistOverlay) twistOverlay.classList.toggle("hidden", !showTwist);
    if (jskOverlay) jskOverlay.classList.toggle("shifted-down", showTwist);

    if (!showNav) {
      if (nav.goalMode) setGoalMode(false);
      if (nav.joystickOpen) setJoystickOpen(false);
      if (estopBanner) estopBanner.classList.add("hidden");
      return;
    }

    const btnAuto = document.getElementById("btn-twist-auto");
    const btnMan = document.getElementById("btn-twist-manual");
    const isManual = nav.twist_mode === "manual";
    if (btnAuto) btnAuto.classList.toggle("active", !isManual);
    if (btnMan) btnMan.classList.toggle("active", isManual);

    // Auto-show joystick when entering MANUAL mode, auto-hide when switching to AUTO
    if (nav.twist_mode !== nav.lastTwistMode) {
      nav.lastTwistMode = nav.twist_mode;
      setJoystickOpen(isManual);
    }

    const btnEstop = document.getElementById("btn-estop");
    const lblEstop = document.getElementById("label-estop");
    const lblSub = document.getElementById("label-estop-sub");
    if (btnEstop) {
      btnEstop.classList.toggle("active", nav.ems);
      btnEstop.setAttribute("aria-pressed", nav.ems ? "true" : "false");
    }
    if (lblEstop) lblEstop.textContent = nav.ems ? "RELEASE" : "E-STOP";
    if (lblSub) lblSub.textContent = nav.ems ? "非常停止中" : "非常停止";
    if (estopBanner) estopBanner.classList.toggle("hidden", !nav.ems);
    if (nav.ems && nav.joyActive) stopManualJoystick();
  }

  function positionPluginsPopover() {
    const btn = document.getElementById("btn-plugins-panel");
    const pop = document.getElementById("popover-plugins");
    if (!btn || !pop) return;
    const r = btn.getBoundingClientRect();
    const w = Math.min(310, window.innerWidth - 16);
    const left = Math.max(8, Math.min(r.left, window.innerWidth - w - 8));
    pop.style.left = `${left}px`;
    pop.style.right = "auto";
    pop.style.top = `${r.bottom + 6}px`;
  }

  function renderPluginsDropdown() {
    const list = document.getElementById("plugin-dropdown-list");
    if (!list) return;
    const exp = state.system.explorer || { available: false, state: "idle" };
    const vis = state.system.pluginVisible || { explorer: true };

    list.innerHTML = "";
    if (!exp.available) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = "有効なプラグインはありません";
      list.appendChild(empty);
      return;
    }

    const st = exp.state || "idle";
    const isActive = (st === "exploring" || st === "initializing" || st === "returning_home");
    const stLabelMap = {
      exploring: "探索中",
      initializing: "初期化中",
      returning_home: "帰還中",
      paused: "一時停止",
      completed: "探索完了",
      idle: "待機中",
    };

    const row = document.createElement("div");
    row.className = "plugin-row";

    const info = document.createElement("div");
    info.className = "plugin-row-info";
    const title = document.createElement("div");
    title.className = "plugin-row-title";
    const dot = document.createElement("span");
    dot.className = "mini-dot" + (isActive ? " running" : "");
    const nameSpan = document.createElement("span");
    nameSpan.textContent = "自動探索 (Auto Explorer)";
    title.appendChild(dot);
    title.appendChild(nameSpan);

    const sub = document.createElement("div");
    sub.className = "plugin-row-sub";
    sub.textContent = stLabelMap[st] || st;
    info.appendChild(title);
    info.appendChild(sub);

    const sw = document.createElement("label");
    sw.className = "plugin-switch";
    sw.title = "自動探索コントロールの表示を ON / OFF";
    const cb = document.createElement("input");
    cb.type = "checkbox";
    cb.checked = Boolean(vis.explorer);
    cb.addEventListener("change", () => {
      state.system.pluginVisible.explorer = cb.checked;
      localStorage.setItem("simple_slam_plugin_vis_explorer", cb.checked ? "true" : "false");
      updateExplorerUi();
    });
    const slider = document.createElement("span");
    slider.className = "plugin-switch-slider";
    sw.appendChild(cb);
    sw.appendChild(slider);

    row.appendChild(info);
    row.appendChild(sw);
    list.appendChild(row);
  }

  function updateExplorerUi() {
    const exp = state.system.explorer || { available: false, state: "idle" };
    const vis = state.system.pluginVisible || { explorer: true };
    const locked = Boolean(state.system.conflict && state.system.conflict.active);
    const avail = Boolean(exp.available) && !locked;
    const show = avail && Boolean(vis.explorer);

    const st = exp.state || "idle";
    const isActive = (st === "exploring" || st === "initializing" || st === "returning_home");

    const btnPlug = document.getElementById("btn-plugins-panel");
    const dotPlug = document.getElementById("dot-plugins");
    const lblPlug = document.getElementById("label-plugins-btn");
    if (btnPlug) {
      btnPlug.classList.toggle("hidden", !avail);
      if (!avail) {
        const pop = document.getElementById("popover-plugins");
        if (pop) pop.classList.add("hidden");
        btnPlug.classList.remove("active");
      }
    }
    if (dotPlug) dotPlug.className = "mini-dot" + (isActive ? " running" : "");
    if (lblPlug) lblPlug.textContent = avail ? `Plugins (${vis.explorer ? 1 : 0}/1)` : "Plugins";
    renderPluginsDropdown();

    const group = document.getElementById("explorer-quick-actions");
    const btnToggle = document.getElementById("btn-explore-toggle");
    const dot = document.getElementById("dot-explore");
    const lbl = document.getElementById("label-explore-btn");
    const btnHome = document.getElementById("btn-explore-home");
    if (!group || !btnToggle || !dot || !lbl) return;

    group.classList.toggle("hidden", !show);
    if (!show) return;

    btnToggle.classList.toggle("danger", isActive);
    btnToggle.classList.toggle("primary", !isActive);
    dot.className = "mini-dot" + (isActive ? " running" : "");

    if (st === "exploring") {
      lbl.textContent = "探索停止 (探索中)";
    } else if (st === "initializing") {
      lbl.textContent = "探索停止 (初期化中)";
    } else if (st === "returning_home") {
      lbl.textContent = "探索停止 (帰還中)";
    } else if (st === "paused") {
      lbl.textContent = "探索再開";
    } else if (st === "completed") {
      lbl.textContent = "再探索 (完了)";
    } else {
      lbl.textContent = "探索開始";
    }

    if (btnHome) {
      const canReturn = (st === "exploring" || st === "paused");
      btnHome.classList.toggle("hidden", !canReturn);
    }
  }

  function renderTopicList() {
    const box = document.getElementById("bag-topic-list");
    const q = state.system.topicSearch;
    const topics = state.system.topics;
    box.innerHTML = "";

    let visibleCount = 0;
    const frag = document.createDocumentFragment();
    for (const t of topics) {
      if (q && !t.name.toLowerCase().includes(q) && !t.type.toLowerCase().includes(q)) continue;
      visibleCount++;
      const heavy = isHeavyTopic(t.name, t.type);
      const row = document.createElement("label");
      row.className = "topic-item";

      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = state.system.selectedTopics.has(t.name);
      cb.disabled = state.system.rosbag.recording;
      cb.addEventListener("change", () => {
        if (cb.checked) state.system.selectedTopics.add(t.name);
        else state.system.selectedTopics.delete(t.name);
        updateTopicCountBadge();
      });

      const nameEl = document.createElement("span");
      nameEl.className = "topic-name";
      nameEl.textContent = t.name;
      nameEl.title = t.name;

      const typeEl = document.createElement("span");
      typeEl.className = "topic-type";
      typeEl.textContent = (t.type || "").split("/").pop() || "";
      typeEl.title = t.type || "";

      row.appendChild(cb);
      row.appendChild(nameEl);
      if (heavy) {
        const tag = document.createElement("span");
        tag.className = "topic-heavy-tag";
        tag.textContent = "heavy";
        row.appendChild(tag);
      }
      row.appendChild(typeEl);
      frag.appendChild(row);
    }

    if (visibleCount === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = topics.length === 0 ? "No active ROS 2 topics found." : "No topics match filter.";
      box.appendChild(empty);
    } else {
      box.appendChild(frag);
    }
    updateTopicCountBadge();
  }

  function updateTopicCountBadge() {
    const activeNames = new Set(state.system.topics.map((t) => t.name));
    let selectedActive = 0;
    for (const n of state.system.selectedTopics) {
      if (activeNames.has(n)) selectedActive++;
    }
    document.getElementById("bag-topic-count").textContent = `${selectedActive} / ${state.system.topics.length}`;
  }

  function updateRosbagUi() {
    const bag = state.system.rosbag;
    const dotTop = document.getElementById("dot-rosbag");
    const dotBan = document.getElementById("dot-bag-banner");
    const lblTop = document.getElementById("label-rosbag-btn");
    const txtBan = document.getElementById("bag-status-text");
    const btnStart = document.getElementById("btn-bag-start");
    const btnStop = document.getElementById("btn-bag-stop");
    const dirInput = document.getElementById("bag-dir-input");
    const nameInput = document.getElementById("bag-name-input");

    dotTop.className = "mini-dot" + (bag.recording ? " recording" : "");
    dotBan.className = "mini-dot" + (bag.recording ? " recording" : "");
    lblTop.textContent = bag.recording ? `REC ${formatDuration(bag.duration_sec)}` : "Rosbag";
    txtBan.textContent = bag.recording
      ? `RECORDING (${formatDuration(bag.duration_sec)}) -> ${bag.output_path}`
      : `IDLE (save to: ${dirInput.value || bag.default_dir || "~/rosbag"})`;

    btnStart.disabled = bag.recording;
    btnStop.disabled = !bag.recording;
    dirInput.disabled = bag.recording;
    nameInput.disabled = bag.recording;
    document.querySelectorAll("#bag-topic-list input[type='checkbox']").forEach((cb) => {
      cb.disabled = bag.recording;
    });
  }

  // JSK PieChart SVG Gauge Builder & Updater
  const JSK_ARC_RADIUS = 31;
  const JSK_ARC_CIRC = 2 * Math.PI * JSK_ARC_RADIUS;
  const JSK_GAUGES = [
    { key: "cpu",  label: "CPU"  },
    { key: "mem",  label: "MEM"  },
    { key: "temp", label: "TEMP" },
    { key: "disk", label: "DISK" },
  ];

  function initJskPieContainer(containerId) {
    const box = document.getElementById(containerId);
    if (!box) return;
    box.innerHTML = "";
    for (const g of JSK_GAUGES) {
      const wrap = document.createElement("div");
      wrap.className = "jsk-pie";
      wrap.dataset.gaugeKey = g.key;
      wrap.innerHTML = `
        <svg viewBox="0 0 100 116" aria-label="${g.label}">
          <circle class="jsk-pie-outer" cx="50" cy="48" r="42" />
          <circle class="jsk-pie-track" cx="50" cy="48" r="${JSK_ARC_RADIUS}" />
          <circle class="jsk-pie-arc" cx="50" cy="48" r="${JSK_ARC_RADIUS}"
            stroke-dasharray="${JSK_ARC_CIRC.toFixed(2)}"
            stroke-dashoffset="${JSK_ARC_CIRC.toFixed(2)}"
            transform="rotate(-90 50 48)" />
          <text class="jsk-pie-val" x="50" y="48">--</text>
          <text class="jsk-pie-label" x="50" y="108">${g.label}</text>
        </svg>
      `;
      box.appendChild(wrap);
    }
  }

  function updateJskPie(key, fraction, text, severity, visible = true) {
    const clamped = Math.min(1, Math.max(0, Number(fraction) || 0));
    const offset = JSK_ARC_CIRC * (1 - clamped);
    document.querySelectorAll(`.jsk-pie[data-gauge-key="${key}"]`).forEach((el) => {
      el.style.display = visible ? "" : "none";
      el.classList.remove("warn", "hot");
      if (severity === "warn") el.classList.add("warn");
      else if (severity === "hot") el.classList.add("hot");
      const arc = el.querySelector(".jsk-pie-arc");
      const val = el.querySelector(".jsk-pie-val");
      if (arc) arc.setAttribute("stroke-dashoffset", offset.toFixed(2));
      if (val) val.textContent = text;
    });
  }

  function updateSysmonUi() {
    const m = state.system.metrics;
    if (!m) return;

    const cpu = Number(m.cpu) || 0;
    const memPct = Number(m.mem_pct) || 0;
    const memUsedGb = (Number(m.mem_used_mb) || 0) / 1024;
    const memTotalGb = (Number(m.mem_total_mb) || 0) / 1024;
    const diskFreeGb = Number(m.disk_free_gb) || 0;
    const diskTotalGb = Number(m.disk_total_gb) || 0;
    const diskPct = Number(m.disk_pct) || 0;
    const hasTemp = Boolean(m.has_temp);
    const tempC = Number(m.temp_c) || 0;

    // Top bar compact label & severity dot
    const dotTop = document.getElementById("dot-sysmon");
    const lblTop = document.getElementById("label-sysmon-btn");
    const cpuSev = cpu >= 90 ? "hot" : cpu >= 75 ? "warn" : "";
    const memSev = memPct >= 90 ? "hot" : memPct >= 80 ? "warn" : "";
    const tempSev = tempC >= 80 ? "hot" : tempC >= 70 ? "warn" : "";
    const diskSev = diskPct >= 92 ? "hot" : diskPct >= 82 ? "warn" : "";
    const sev = (cpuSev === "hot" || memSev === "hot" || (hasTemp && tempSev === "hot"))
      ? "hot"
      : (cpuSev === "warn" || memSev === "warn" || (hasTemp && tempSev === "warn")) ? "warn" : "running";
    dotTop.className = "mini-dot " + sev;
    lblTop.textContent = `CPU ${Math.round(cpu)}% · MEM ${Math.round(memPct)}%`;

    // Update JSK-style PieCharts (both 3D overlay and System Monitor popover)
    updateJskPie("cpu",  cpu / 100,    `${Math.round(cpu)}%`,    cpuSev,  true);
    updateJskPie("mem",  memPct / 100, `${Math.round(memPct)}%`, memSev,  true);
    updateJskPie("temp", tempC / 100,  `${Math.round(tempC)}°`,  tempSev, hasTemp);
    updateJskPie("disk", diskPct / 100,`${Math.round(diskPct)}%`,diskSev, true);

    // Telemetry HUD Sys row
    const tempSuffix = hasTemp ? ` / ${tempC.toFixed(0)}°C` : "";
    document.getElementById("stat-sys").textContent = `CPU ${cpu.toFixed(0)}% / MEM ${memPct.toFixed(0)}%${tempSuffix}`;
    updateHudSummary();

    // Popover details
    const cores = Array.isArray(m.cores) ? m.cores : [];
    document.getElementById("sysmon-cpu-val").textContent = `${cpu.toFixed(1)}% (${cores.length} cores)`;
    document.getElementById("sysmon-mem-val").textContent = `${memUsedGb.toFixed(1)} / ${memTotalGb.toFixed(1)} GB`;
    document.getElementById("sysmon-disk-val").textContent = `${diskFreeGb.toFixed(1)} / ${diskTotalGb.toFixed(1)} GB`;

    const tempRow = document.getElementById("sysmon-temp-row");
    if (hasTemp) {
      tempRow.style.display = "";
      const tempValEl = document.getElementById("sysmon-temp-val");
      tempValEl.textContent = `${tempC.toFixed(1)} °C`;
      tempValEl.style.color = tempC >= 80 ? "#f87171" : tempC >= 70 ? "#fbbf24" : "";
    } else {
      tempRow.style.display = "none";
    }

    if (Array.isArray(m.load) && m.load.length === 3) {
      document.getElementById("sysmon-load-val").textContent =
        `${Number(m.load[0]).toFixed(2)} / ${Number(m.load[1]).toFixed(2)} / ${Number(m.load[2]).toFixed(2)}`;
    }

    // Per-core bars
    const coresBox = document.getElementById("sysmon-cores");
    if (cores.length > 0) {
      if (coresBox.childElementCount !== cores.length) {
        coresBox.innerHTML = "";
        for (let i = 0; i < cores.length; i++) {
          const cell = document.createElement("div");
          cell.className = "core-cell";
          cell.innerHTML = `<div class="core-head"><span>C${i}</span><span class="c-pct">0%</span></div><div class="core-bar"><div class="c-fill" style="width:0%"></div></div>`;
          coresBox.appendChild(cell);
        }
      }
      for (let i = 0; i < cores.length; i++) {
        const val = Math.min(100, Math.max(0, Number(cores[i]) || 0));
        const cell = coresBox.children[i];
        cell.querySelector(".c-pct").textContent = `${Math.round(val)}%`;
        const fill = cell.querySelector(".c-fill");
        fill.style.width = `${val}%`;
        fill.style.background = val >= 90 ? "#ef4444" : val >= 75 ? "#f59e0b" : "#19d8cc";
      }
    }

    // Render 60s history chart if popover is visible
    if (!document.getElementById("popover-sysmon").classList.contains("hidden")) {
      renderSysmonChart();
    }
  }

  function renderSysmonChart() {
    const canvas = document.getElementById("canvas-sysmon");
    if (!canvas) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(100, Math.floor((canvas.clientWidth || 316) * dpr));
    const h = Math.max(60, Math.floor((canvas.clientHeight || 86) * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }

    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, w, h);

    // Subtle horizontal guide lines (25%, 50%, 75%)
    ctx.strokeStyle = "rgba(139, 152, 173, 0.16)";
    ctx.lineWidth = 1;
    for (const frac of [0.25, 0.5, 0.75]) {
      const y = Math.round(h * frac) + 0.5;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }

    const drawSeries = (arr, strokeColor, fillColor) => {
      if (arr.length < 2) return;
      const maxPts = 60;
      const stepX = w / (maxPts - 1);
      const offset = maxPts - arr.length;

      ctx.beginPath();
      for (let i = 0; i < arr.length; i++) {
        const x = (offset + i) * stepX;
        const y = h - (Math.min(100, Math.max(0, arr[i])) / 100) * (h - 6 * dpr) - 3 * dpr;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.strokeStyle = strokeColor;
      ctx.lineWidth = 1.8 * dpr;
      ctx.stroke();

      if (fillColor) {
        ctx.lineTo(w, h);
        ctx.lineTo(offset * stepX, h);
        ctx.closePath();
        ctx.fillStyle = fillColor;
        ctx.fill();
      }
    };

    drawSeries(state.system.memHistory, "#22c55e", "rgba(34, 197, 94, 0.10)");
    drawSeries(state.system.cpuHistory, "#19d8cc", "rgba(25, 216, 204, 0.16)");
  }

  function openShutdownModal() {
    closeAllPopovers();
    const lines = [];
    lines.push(`SLAM: ${state.system.slam.running ? "RUNNING (" + state.system.slam.launch_file + ")" : "IDLE"}`);
    lines.push(`Rosbag: ${state.system.rosbag.recording ? "RECORDING (" + formatDuration(state.system.rosbag.duration_sec) + ")" : "IDLE"}`);
    document.getElementById("shutdown-active-info").textContent = lines.join("\n");
    document.getElementById("shutdown-active-info").style.whiteSpace = "pre-line";
    document.getElementById("btn-shutdown-confirm").disabled = false;
    document.getElementById("modal-shutdown").classList.remove("hidden");
  }

  function closeShutdownModal() {
    document.getElementById("modal-shutdown").classList.add("hidden");
  }

  // Bind Top Popover & Modal Events
  document.getElementById("btn-viewer-switcher").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-viewer-switcher", "btn-viewer-switcher", () => {
      positionViewerSwitcher();
      renderViewerSwitcher();
      probePeerViewers();
    });
  });

  document.getElementById("btn-viewer-refresh").addEventListener("click", (e) => {
    e.stopPropagation();
    state.system.viewers.probeState.clear();
    probePeerViewers();
  });

  window.addEventListener("resize", () => {
    const pop = document.getElementById("popover-viewer-switcher");
    if (pop && !pop.classList.contains("hidden")) {
      positionViewerSwitcher();
    }
  });

  document.getElementById("btn-slam-panel").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-slam", "btn-slam-panel", () => sendServerAction("refresh_launch_files"));
  });

  document.getElementById("btn-rosbag-panel").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-rosbag", "btn-rosbag-panel", () => sendServerAction("refresh_topics"));
  });

  document.getElementById("btn-sysmon-panel").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-sysmon", "btn-sysmon-panel", () => {
      updateSysmonUi();
      requestAnimationFrame(renderSysmonChart);
    });
  });

  document.querySelectorAll("[data-close-popover]").forEach((btn) => {
    btn.addEventListener("click", closeAllPopovers);
  });

  document.addEventListener("click", (e) => {
    if (!e.target.closest(".top-popover") && !e.target.closest("#system-actions") && !e.target.closest("#btn-viewer-switcher")) {
      closeAllPopovers();
    }
  });

  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape") {
      closeAllPopovers();
      closeShutdownModal();
      closeDeleteBagsModal();
      closeDeleteMapsModal();
    }
  });

  // SLAM Launch actions
  document.getElementById("slam-launch-select").addEventListener("change", (e) => {
    localStorage.setItem("simple_slam_launch_file", e.target.value);
  });

  function applyLaunchDir() {
    const dir = (document.getElementById("slam-launch-dir-input").value || "").trim();
    if (dir) {
      localStorage.setItem("simple_slam_launch_dir", dir);
    } else {
      localStorage.removeItem("simple_slam_launch_dir");
    }
    state.system.showLaunchToast = true;
    sendServerAction("refresh_launch_files", { launch_dir: dir });
  }

  document.getElementById("btn-apply-launch-dir").addEventListener("click", applyLaunchDir);
  document.getElementById("slam-launch-dir-input").addEventListener("keydown", (e) => {
    if (e.key === "Enter") applyLaunchDir();
  });

  document.getElementById("btn-refresh-launch").addEventListener("click", applyLaunchDir);

  document.getElementById("btn-slam-start").addEventListener("click", () => {
    const file = document.getElementById("slam-launch-select").value;
    if (!file) {
      showToast("Select a launch file first.", "error");
      return;
    }
    localStorage.setItem("simple_slam_launch_file", file);
    if (state.system.conflict && state.system.conflict.active) {
      openConflictModal(file, state.system.conflict);
      return;
    }
    document.getElementById("btn-slam-start").disabled = true;
    sendServerAction("slam_start", { launch_file: file });
  });

  document.getElementById("btn-slam-stop").addEventListener("click", () => {
    document.getElementById("btn-slam-stop").disabled = true;
    sendServerAction("slam_stop");
  });

  document.getElementById("btn-slam-stop-peer").addEventListener("click", () => {
    document.getElementById("btn-slam-stop-peer").disabled = true;
    sendServerAction("stop_peer_launch");
  });
  document.getElementById("btn-conflict-close").addEventListener("click", closeConflictModal);
  document.getElementById("btn-conflict-cancel").addEventListener("click", closeConflictModal);
  document.getElementById("btn-conflict-stop-only").addEventListener("click", () => {
    document.getElementById("btn-conflict-stop-only").disabled = true;
    sendServerAction("stop_peer_launch");
  });
  document.getElementById("btn-conflict-stop-start").addEventListener("click", () => {
    const file = state.system.pendingLaunchFile || document.getElementById("slam-launch-select").value;
    if (!file) return;
    document.getElementById("btn-conflict-stop-start").disabled = true;
    sendServerAction("slam_start", { launch_file: file, stop_peer: true });
  });

  // Peer Lock Overlay buttons (when simple_localization is active)
  document.getElementById("btn-lock-goto-peer").addEventListener("click", () => {
    const port = (state.system.conflict && state.system.conflict.peer_port) || 8082;
    window.location.href = buildViewerUrl(port);
  });
  document.getElementById("btn-lock-stop-peer").addEventListener("click", () => {
    document.getElementById("btn-lock-stop-peer").disabled = true;
    sendServerAction("stop_peer_launch");
  });

  // Optional mpc_navigation Bridge Controls (AUTO/MANUAL, E-STOP, Goal Mode, Manual Joystick)
  document.getElementById("btn-twist-auto").addEventListener("click", () => {
    setJoystickOpen(false);
    sendServerAction("twist_switch", { source: "auto" });
  });
  document.getElementById("btn-twist-manual").addEventListener("click", () => {
    setJoystickOpen(true);
    sendServerAction("twist_switch", { source: "manual" });
  });
  document.getElementById("btn-estop").addEventListener("click", () => {
    const next = !state.system.nav.ems;
    if (next) stopManualJoystick();
    sendServerAction("emergency_stop", { enable: next });
  });
  document.getElementById("btn-estop-release").addEventListener("click", () => {
    sendServerAction("emergency_stop", { enable: false });
  });
  document.getElementById("btn-set-goal-mode").addEventListener("click", () => {
    setGoalMode(!state.system.nav.goalMode);
  });
  document.getElementById("btn-goal-mode-cancel").addEventListener("click", () => setGoalMode(false));
  document.getElementById("btn-stop-nav").addEventListener("click", () => sendServerAction("stop_nav"));

  const btnPluginsPanel = document.getElementById("btn-plugins-panel");
  if (btnPluginsPanel) {
    btnPluginsPanel.addEventListener("click", (e) => {
      e.stopPropagation();
      togglePopover("popover-plugins", "btn-plugins-panel", () => {
        positionPluginsPopover();
        renderPluginsDropdown();
      });
    });
  }
  window.addEventListener("resize", () => {
    const ppop = document.getElementById("popover-plugins");
    if (ppop && !ppop.classList.contains("hidden")) {
      positionPluginsPopover();
    }
  });

  const btnExploreToggle = document.getElementById("btn-explore-toggle");
  if (btnExploreToggle) {
    btnExploreToggle.addEventListener("click", () => {
      const st = (state.system.explorer && state.system.explorer.state) || "idle";
      const isActive = (st === "exploring" || st === "initializing" || st === "returning_home");
      sendServerAction("explorer_control", { cmd: isActive ? "stop" : "start" });
    });
  }
  const btnExploreHome = document.getElementById("btn-explore-home");
  if (btnExploreHome) {
    btnExploreHome.addEventListener("click", () => {
      sendServerAction("explorer_control", { cmd: "return_home" });
    });
  }

  document.getElementById("btn-joystick-close").addEventListener("click", () => setJoystickOpen(false));
  document.getElementById("btn-joy-stop").addEventListener("click", stopManualJoystick);

  // Draggable joystick window
  (function initJoystickDragAndPad() {
    const box = document.getElementById("joystick-overlay");
    const bar = document.getElementById("joystick-drag-bar");
    const pad = document.getElementById("joy-pad");
    if (!box || !bar || !pad) return;

    let movingBox = false, startX = 0, startY = 0, origLeft = 0, origTop = 0;
    bar.addEventListener("pointerdown", (e) => {
      if (e.target.closest("button")) return;
      const r = box.getBoundingClientRect();
      const pr = box.parentElement.getBoundingClientRect();
      box.style.left = `${r.left - pr.left}px`;
      box.style.top = `${r.top - pr.top}px`;
      box.style.right = "auto";
      box.style.bottom = "auto";
      origLeft = r.left - pr.left;
      origTop = r.top - pr.top;
      startX = e.clientX;
      startY = e.clientY;
      movingBox = true;
      bar.setPointerCapture(e.pointerId);
    });
    bar.addEventListener("pointermove", (e) => {
      if (!movingBox) return;
      box.style.left = `${Math.max(4, origLeft + (e.clientX - startX))}px`;
      box.style.top = `${Math.max(4, origTop + (e.clientY - startY))}px`;
    });
    bar.addEventListener("pointerup", () => { movingBox = false; });

    let padPointerId = null;
    const applyStick = (clientX, clientY) => {
      const r = pad.getBoundingClientRect();
      const cx = r.left + r.width / 2;
      const cy = r.top + r.height / 2;
      const maxR = r.width * 0.36;
      let dx = (clientX - cx) / maxR;
      let dy = (clientY - cy) / maxR;
      const mag = Math.hypot(dx, dy);
      if (mag > 1) { dx /= mag; dy /= mag; }
      const nav = state.system.nav;
      nav.joyVx = -dy * nav.max_vx;
      nav.joyW = -dx * nav.max_w;
      nav.joyActive = true;
      updateJoystickVisual(dx, dy);
      sendServerAction("manual_twist", { vx: nav.joyVx, vy: 0, w: nav.joyW, stop: false });
    };
    pad.addEventListener("pointerdown", (e) => {
      if (state.system.nav.ems) return;
      padPointerId = e.pointerId;
      pad.setPointerCapture(e.pointerId);
      applyStick(e.clientX, e.clientY);
    });
    pad.addEventListener("pointermove", (e) => {
      if (padPointerId !== e.pointerId) return;
      applyStick(e.clientX, e.clientY);
    });
    const endPad = (e) => {
      if (padPointerId !== e.pointerId) return;
      padPointerId = null;
      stopManualJoystick();
    };
    pad.addEventListener("pointerup", endPad);
    pad.addEventListener("pointercancel", endPad);

    // Keyboard teleop (WASD / Arrow keys while joystick panel is open) + Esc / G shortcuts
    const pressed = new Set();
    const syncKeys = () => {
      const nav = state.system.nav;
      if (!nav.joystickOpen || nav.ems || !nav.available) return;
      let nx = 0, ny = 0;
      if (pressed.has("KeyW") || pressed.has("ArrowUp")) ny -= 1;
      if (pressed.has("KeyS") || pressed.has("ArrowDown")) ny += 1;
      if (pressed.has("KeyA") || pressed.has("ArrowLeft")) nx -= 1;
      if (pressed.has("KeyD") || pressed.has("ArrowRight")) nx += 1;
      if (nx === 0 && ny === 0) {
        if (nav.joyActive && padPointerId === null) stopManualJoystick();
        return;
      }
      nav.joyVx = -ny * nav.max_vx;
      nav.joyW = -nx * nav.max_w;
      nav.joyActive = true;
      updateJoystickVisual(nx, ny);
      sendServerAction("manual_twist", { vx: nav.joyVx, vy: 0, w: nav.joyW, stop: false });
    };
    window.addEventListener("keydown", (e) => {
      const tag = (e.target && e.target.tagName) || "";
      if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return;
      if (e.key === "Escape" && state.system.nav.goalMode) {
        setGoalMode(false);
        return;
      }
      if ((e.key === "g" || e.key === "G") && state.system.nav.available && state.system.nav.can_goal) {
        setGoalMode(!state.system.nav.goalMode);
        return;
      }
      if (state.system.nav.joystickOpen && ["KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"].includes(e.code)) {
        e.preventDefault();
        pressed.add(e.code);
        syncKeys();
      }
    });
    window.addEventListener("keyup", (e) => {
      if (pressed.delete(e.code)) syncKeys();
    });

    // Periodic 10Hz heartbeat while stick or key is held so deadman timeout stays satisfied
    setInterval(() => {
      const nav = state.system.nav;
      if (nav.joyActive && nav.available && !nav.ems && !(state.system.conflict && state.system.conflict.active)) {
        sendServerAction("manual_twist", { vx: nav.joyVx, vy: nav.joyVy, w: nav.joyW, stop: false });
      }
    }, 100);
  })();

  // Rosbag actions
  document.getElementById("bag-dir-input").addEventListener("input", (e) => {
    localStorage.setItem("simple_slam_rosbag_dir", e.target.value);
    updateRosbagUi();
  });

  document.getElementById("bag-topic-search").addEventListener("input", (e) => {
    state.system.topicSearch = e.target.value.toLowerCase();
    renderTopicList();
  });

  document.getElementById("btn-topics-exclude-heavy").addEventListener("click", () => {
    state.system.selectedTopics.clear();
    for (const t of state.system.topics) {
      if (!isHeavyTopic(t.name, t.type)) state.system.selectedTopics.add(t.name);
    }
    renderTopicList();
  });

  document.getElementById("btn-topics-all").addEventListener("click", () => {
    state.system.selectedTopics.clear();
    for (const t of state.system.topics) state.system.selectedTopics.add(t.name);
    renderTopicList();
  });

  document.getElementById("btn-topics-none").addEventListener("click", () => {
    state.system.selectedTopics.clear();
    renderTopicList();
  });

  document.getElementById("btn-topics-refresh").addEventListener("click", () => {
    sendServerAction("refresh_topics");
  });

  document.getElementById("btn-bag-start").addEventListener("click", () => {
    const dir = (document.getElementById("bag-dir-input").value || "~/rosbag").trim();
    const bagName = (document.getElementById("bag-name-input").value || "").trim();
    const activeSet = new Set(state.system.topics.map((t) => t.name));
    const topics = Array.from(state.system.selectedTopics).filter((t) => activeSet.has(t));
    if (topics.length === 0) {
      showToast("記録するトピックを1つ以上選択してください。", "error");
      return;
    }
    localStorage.setItem("simple_slam_rosbag_dir", dir);
    document.getElementById("btn-bag-start").disabled = true;
    sendServerAction("rosbag_start", { dir, bag_name: bagName, topics, record_all: false });
  });

  document.getElementById("btn-bag-stop").addEventListener("click", () => {
    document.getElementById("btn-bag-stop").disabled = true;
    sendServerAction("rosbag_stop");
  });

  // Shutdown Modal actions
  document.getElementById("btn-shutdown-open").addEventListener("click", openShutdownModal);
  document.getElementById("btn-shutdown-close").addEventListener("click", closeShutdownModal);
  document.getElementById("btn-shutdown-cancel").addEventListener("click", closeShutdownModal);
  document.getElementById("modal-shutdown").addEventListener("click", (e) => {
    if (e.target.id === "modal-shutdown") closeShutdownModal();
  });
  document.getElementById("btn-shutdown-confirm").addEventListener("click", () => {
    document.getElementById("btn-shutdown-confirm").disabled = true;
    sendServerAction("system_shutdown", { confirm: true });
  });

  // =========================================================================
  // 8.6 Rosbag Management Tab (List & Delete)
  // =========================================================================
  function formatBytes(bytes) {
    const b = Math.max(0, Number(bytes) || 0);
    if (b >= 1024 * 1024 * 1024) return `${(b / (1024 * 1024 * 1024)).toFixed(2)} GB`;
    if (b >= 1024 * 1024) return `${(b / (1024 * 1024)).toFixed(1)} MB`;
    if (b >= 1024) return `${(b / 1024).toFixed(1)} KB`;
    return `${b} B`;
  }

  function requestRosbagList() {
    const dirInput = document.getElementById("bagmgr-dir-input");
    const dir = (dirInput.value || localStorage.getItem("simple_slam_rosbag_dir") || "~/rosbag").trim();
    dirInput.value = dir;
    state.system.bagMgr.dir = dir;
    localStorage.setItem("simple_slam_rosbag_dir", dir);
    sendServerAction("rosbag_list", { dir });
  }

  function handleRosbagList(msg) {
    const mgr = state.system.bagMgr;
    mgr.dir = msg.dir || mgr.dir;
    mgr.resolvedDir = msg.resolved_dir || mgr.dir;
    mgr.exists = Boolean(msg.exists);
    mgr.bags = Array.isArray(msg.bags) ? msg.bags : [];
    mgr.totalBytes = Number(msg.total_bytes) || 0;
    mgr.diskFreeGb = Number(msg.disk_free_gb) || 0;
    mgr.diskTotalGb = Number(msg.disk_total_gb) || 0;

    // Keep only selections that still exist and are not recording
    const validNames = new Set(mgr.bags.filter((b) => !b.is_recording).map((b) => b.name));
    for (const n of Array.from(mgr.selected)) {
      if (!validNames.has(n)) mgr.selected.delete(n);
    }
    renderRosbagList();
  }

  function updateBagMgrButtons() {
    const cnt = state.system.bagMgr.selected.size;
    const btn = document.getElementById("btn-bagmgr-delete-selected");
    btn.textContent = `Delete Selected (${cnt})`;
    btn.disabled = cnt === 0;
  }

  function renderRosbagList() {
    const mgr = state.system.bagMgr;
    const summaryEl = document.getElementById("bagmgr-summary");
    const listEl = document.getElementById("bagmgr-list");

    if (!mgr.exists) {
      summaryEl.textContent = `Directory not found: ${mgr.resolvedDir}`;
      listEl.innerHTML = `<div class="topic-empty">ディレクトリが存在しません: ${mgr.resolvedDir}</div>`;
      updateBagMgrButtons();
      return;
    }

    summaryEl.textContent =
      `${mgr.resolvedDir}  |  ${mgr.bags.length} bag(s) (${formatBytes(mgr.totalBytes)})  |  Free: ${mgr.diskFreeGb.toFixed(1)} / ${mgr.diskTotalGb.toFixed(1)} GB`;

    const q = mgr.search;
    listEl.innerHTML = "";
    const frag = document.createDocumentFragment();
    let visible = 0;

    for (const bag of mgr.bags) {
      if (q && !bag.name.toLowerCase().includes(q)) continue;
      visible++;

      const card = document.createElement("div");
      card.className = "bag-card" + (mgr.selected.has(bag.name) ? " selected" : "");

      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = mgr.selected.has(bag.name);
      cb.disabled = bag.is_recording;
      cb.addEventListener("change", () => {
        if (cb.checked) mgr.selected.add(bag.name);
        else mgr.selected.delete(bag.name);
        card.classList.toggle("selected", cb.checked);
        updateBagMgrButtons();
      });

      const info = document.createElement("div");
      info.className = "bag-card-info";
      info.addEventListener("click", () => {
        if (bag.is_recording) return;
        cb.checked = !cb.checked;
        cb.dispatchEvent(new Event("change"));
      });

      const title = document.createElement("div");
      title.className = "bag-card-title";

      const nameSpan = document.createElement("span");
      nameSpan.className = "bag-name";
      nameSpan.textContent = bag.name;
      title.appendChild(nameSpan);

      if (bag.is_recording) {
        const recBadge = document.createElement("span");
        recBadge.className = "bag-badge rec";
        recBadge.textContent = "RECORDING";
        title.appendChild(recBadge);
      } else {
        const stBadge = document.createElement("span");
        stBadge.className = "bag-badge" + (bag.has_metadata ? "" : " incomplete");
        stBadge.textContent = bag.has_metadata ? (bag.storage || "bag") : "incomplete";
        title.appendChild(stBadge);
      }

      const meta = document.createElement("div");
      meta.className = "bag-meta";
      meta.innerHTML = `<span class="bag-size">${formatBytes(bag.size_bytes)}</span><span>${bag.file_count} files</span><span>${bag.modified || "-"}</span>`;

      info.appendChild(title);
      info.appendChild(meta);

      const delBtn = document.createElement("button");
      delBtn.className = "mini-btn danger";
      delBtn.textContent = "Delete";
      delBtn.disabled = bag.is_recording;
      delBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        openDeleteBagsModal([bag.name]);
      });

      card.appendChild(cb);
      card.appendChild(info);
      card.appendChild(delBtn);
      frag.appendChild(card);
    }

    if (visible === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = mgr.bags.length === 0 ? "このディレクトリに rosbag はありません。" : "条件に一致する rosbag がありません。";
      listEl.appendChild(empty);
    } else {
      listEl.appendChild(frag);
    }
    updateBagMgrButtons();
  }

  function openDeleteBagsModal(names) {
    if (!names || names.length === 0) return;
    const mgr = state.system.bagMgr;
    mgr.pendingDeleteNames = names.slice();
    const byName = new Map(mgr.bags.map((b) => [b.name, b]));
    let totalBytes = 0;
    const lines = names.map((n) => {
      const b = byName.get(n);
      if (b) totalBytes += b.size_bytes;
      return `• ${n} (${b ? formatBytes(b.size_bytes) : "?"})`;
    });
    document.getElementById("delbag-warn-text").textContent =
      `${names.length} 件の rosbag（合計 ${formatBytes(totalBytes)}）を完全に削除しますか？`;
    document.getElementById("delbag-target-list").textContent = lines.join("\n");
    document.getElementById("btn-delbag-confirm").disabled = false;
    document.getElementById("modal-delete-bags").classList.remove("hidden");
  }

  function closeDeleteBagsModal() {
    document.getElementById("modal-delete-bags").classList.add("hidden");
    state.system.bagMgr.pendingDeleteNames = [];
  }

  document.getElementById("btn-bagmgr-refresh").addEventListener("click", requestRosbagList);
  document.getElementById("bagmgr-dir-input").addEventListener("keydown", (e) => {
    if (e.key === "Enter") requestRosbagList();
  });
  document.getElementById("bagmgr-search").addEventListener("input", (e) => {
    state.system.bagMgr.search = e.target.value.toLowerCase();
    renderRosbagList();
  });
  document.getElementById("btn-bagmgr-select-all").addEventListener("click", () => {
    const mgr = state.system.bagMgr;
    const q = mgr.search;
    for (const b of mgr.bags) {
      if (b.is_recording) continue;
      if (q && !b.name.toLowerCase().includes(q)) continue;
      mgr.selected.add(b.name);
    }
    renderRosbagList();
  });
  document.getElementById("btn-bagmgr-clear-sel").addEventListener("click", () => {
    state.system.bagMgr.selected.clear();
    renderRosbagList();
  });
  document.getElementById("btn-bagmgr-delete-selected").addEventListener("click", () => {
    const names = Array.from(state.system.bagMgr.selected);
    openDeleteBagsModal(names);
  });

  document.getElementById("btn-delbag-close").addEventListener("click", closeDeleteBagsModal);
  document.getElementById("btn-delbag-cancel").addEventListener("click", closeDeleteBagsModal);
  document.getElementById("modal-delete-bags").addEventListener("click", (e) => {
    if (e.target.id === "modal-delete-bags") closeDeleteBagsModal();
  });
  document.getElementById("btn-delbag-confirm").addEventListener("click", () => {
    const names = state.system.bagMgr.pendingDeleteNames;
    if (!names || names.length === 0) return;
    document.getElementById("btn-delbag-confirm").disabled = true;
    sendServerAction("rosbag_delete", {
      dir: state.system.bagMgr.dir,
      names,
      confirm: true,
    });
  });

  // =========================================================================
  // 8.65 Saved Maps Management Tab (List, 3D/2D Preview & Delete)
  // =========================================================================
  function requestMapList() {
    const dirInput = document.getElementById("mapmgr-dir-input");
    const dir = (dirInput.value || localStorage.getItem("simple_slam_map_dir") || "~/map").trim();
    dirInput.value = dir;
    state.system.mapMgr.dir = dir;
    localStorage.setItem("simple_slam_map_dir", dir);
    sendServerAction("map_list", { dir });
  }

  function handleMapList(msg) {
    const mgr = state.system.mapMgr;
    mgr.dir = msg.dir || mgr.dir;
    mgr.resolvedDir = msg.resolved_dir || mgr.dir;
    mgr.exists = Boolean(msg.exists);
    mgr.maps = Array.isArray(msg.maps) ? msg.maps : [];
    mgr.totalBytes = Number(msg.total_bytes) || 0;
    mgr.diskFreeGb = Number(msg.disk_free_gb) || 0;
    mgr.diskTotalGb = Number(msg.disk_total_gb) || 0;

    const validNames = new Set(mgr.maps.map((m) => m.name));
    for (const n of Array.from(mgr.selected)) {
      if (!validNames.has(n)) mgr.selected.delete(n);
    }
    if (mgr.activeName && !validNames.has(mgr.activeName)) {
      clearSavedMapPreview();
    }
    renderMapList();
  }

  function updateMapMgrButtons() {
    const mgr = state.system.mapMgr;
    const cnt = mgr.selected.size;
    const btn = document.getElementById("btn-mapmgr-delete-selected");
    btn.textContent = `Delete Selected (${cnt})`;
    btn.disabled = cnt === 0;
    document.getElementById("btn-mapview-fit").disabled = !mgr.activeName;
    document.getElementById("btn-mapview-delete-active").disabled = !mgr.activeName;
  }

  function setMapPreviewPlaceholder(which, text, hidden) {
    const el = document.getElementById(which === "3d" ? "mapview-status-3d" : "mapview-status-2d");
    if (!el) return;
    if (text !== null) el.textContent = text;
    el.classList.toggle("hidden", Boolean(hidden));
  }

  function clearSavedMapPreview() {
    const mgr = state.system.mapMgr;
    if (mgr.abortCtrl) {
      mgr.abortCtrl.abort();
      mgr.abortCtrl = null;
    }
    mgr.loadSeq++;
    mgr.activeName = "";
    mgr.active3dInfo = "";
    mgr.active2dInfo = "";
    savedMapScene3D.clearAll();
    savedMapGrid2D.clear();
    document.getElementById("mapmgr-active-name").textContent = "マップを選択してください";
    document.getElementById("mapmgr-active-meta").textContent = "左の一覧からクリックすると 3D 点群マップ・2D マップを表示します";
    document.getElementById("mapview-badge-3d").textContent = "3D Point Cloud (map.pcd)";
    document.getElementById("mapview-badge-2d").textContent = "2D Occupancy Grid (map.pgm)";
    setMapPreviewPlaceholder("3d", "左の一覧からマップを選択してください", false);
    setMapPreviewPlaceholder("2d", "左の一覧からマップを選択してください", false);
    updateMapMgrButtons();
  }

  function updateActiveMapMetaLine() {
    const mgr = state.system.mapMgr;
    const parts = [];
    if (mgr.active3dInfo) parts.push(mgr.active3dInfo);
    if (mgr.active2dInfo) parts.push(mgr.active2dInfo);
    document.getElementById("mapmgr-active-meta").textContent = parts.length > 0 ? parts.join("  |  ") : "Loading...";
  }

  async function loadSavedMapPreview(mapEntry) {
    const mgr = state.system.mapMgr;
    if (!mapEntry) return;
    if (mgr.abortCtrl) {
      mgr.abortCtrl.abort();
    }
    const ctrl = new AbortController();
    mgr.abortCtrl = ctrl;
    const seq = ++mgr.loadSeq;
    mgr.activeName = mapEntry.name;
    mgr.active3dInfo = mapEntry.has_3d ? "3D: Loading..." : "3D: なし";
    mgr.active2dInfo = mapEntry.has_2d ? "2D: Loading..." : "2D: なし";

    document.getElementById("mapmgr-active-name").textContent = mapEntry.name;
    updateActiveMapMetaLine();
    document.getElementById("mapview-badge-3d").textContent = `3D Point Cloud (${mapEntry.pcd_file || "none"})`;
    document.getElementById("mapview-badge-2d").textContent = `2D Occupancy Grid (${mapEntry.pgm_file || "none"})`;

    savedMapScene3D.clearAll();
    savedMapGrid2D.clear();
    setMapPreviewPlaceholder("3d", mapEntry.has_3d ? "3D 点群マップを読み込み中..." : "このマップには 3D 点群 (map.pcd) がありません", false);
    setMapPreviewPlaceholder("2d", mapEntry.has_2d ? "2D マップを読み込み中..." : "このマップには 2D マップ (map.pgm) がありません", false);

    // Highlight active card without resetting scroll position
    document.querySelectorAll("#mapmgr-list .map-card").forEach((el) => {
      el.classList.toggle("viewing", el.dataset.mapName === mapEntry.name);
    });
    updateMapMgrButtons();

    const q = `dir=${encodeURIComponent(mgr.dir)}&name=${encodeURIComponent(mapEntry.name)}`;

    const load3d = async () => {
      if (!mapEntry.has_3d) return;
      try {
        const res = await fetch(`/api/maps/cloud?${q}`, { signal: ctrl.signal, cache: "no-store" });
        if (mgr.loadSeq !== seq) return;
        if (!res.ok) {
          const msg = await res.text();
          mgr.active3dInfo = "3D: 読込失敗";
          setMapPreviewPlaceholder("3d", `3D 読込エラー: ${msg}`, false);
          updateActiveMapMetaLine();
          return;
        }
        const totalPts = Number(res.headers.get("X-Map-Total-Points")) || 0;
        const buf = await res.arrayBuffer();
        if (mgr.loadSeq !== seq) return;
        if (buf.byteLength < 8) {
          mgr.active3dInfo = "3D: 0 pts";
          setMapPreviewPlaceholder("3d", "点群が空です", false);
          updateActiveMapMetaLine();
          return;
        }
        const view = new DataView(buf);
        const count = view.getUint32(4, true);
        if (count === 0 || buf.byteLength < 8 + count * 12) {
          mgr.active3dInfo = "3D: 0 pts";
          setMapPreviewPlaceholder("3d", "点群が空です", false);
          updateActiveMapMetaLine();
          return;
        }
        const floats = new Float32Array(buf, 8, count * 3);
        savedMapScene3D.uploadFloat32("global", floats, count);
        savedMapScene3D.fitPointCloud(floats, count);
        const suffix = totalPts > count ? ` / ${totalPts.toLocaleString()} total` : "";
        mgr.active3dInfo = `3D: ${count.toLocaleString()} pts${suffix}`;
        document.getElementById("mapview-badge-3d").textContent = `3D Point Cloud (${count.toLocaleString()} pts)`;
        setMapPreviewPlaceholder("3d", "", true);
        updateActiveMapMetaLine();
      } catch (err) {
        if (err && err.name === "AbortError") return;
        if (mgr.loadSeq !== seq) return;
        mgr.active3dInfo = "3D: 読込エラー";
        setMapPreviewPlaceholder("3d", "3D 点群の読み込みに失敗しました", false);
        updateActiveMapMetaLine();
      }
    };

    const load2d = async () => {
      if (!mapEntry.has_2d) return;
      try {
        const res = await fetch(`/api/maps/grid?${q}`, { signal: ctrl.signal, cache: "no-store" });
        if (mgr.loadSeq !== seq) return;
        if (!res.ok) {
          const msg = await res.text();
          mgr.active2dInfo = "2D: 読込失敗";
          setMapPreviewPlaceholder("2d", `2D 読込エラー: ${msg}`, false);
          updateActiveMapMetaLine();
          return;
        }
        const buf = await res.arrayBuffer();
        if (mgr.loadSeq !== seq) return;
        const decoded = decodeOccupancyGridFrame(buf);
        if (!decoded) {
          mgr.active2dInfo = "2D: 解析失敗";
          setMapPreviewPlaceholder("2d", "2D グリッドデータの解析に失敗しました", false);
          updateActiveMapMetaLine();
          return;
        }
        savedMapGrid2D.updateMap(decoded.meta, decoded.rgba, true);
        savedMapScene3D.uploadGridTexture(decoded.meta, decoded.rgba);
        savedMapScene3D.fitGridBounds(decoded.meta);
        const m = decoded.meta;
        mgr.active2dInfo = `2D: ${m.width}x${m.height} (${m.resolution.toFixed(3)} m/px)`;
        document.getElementById("mapview-badge-2d").textContent =
          `2D Grid (${m.width}x${m.height}, ${m.resolution.toFixed(2)}m/px)`;
        setMapPreviewPlaceholder("2d", "", true);
        updateActiveMapMetaLine();
      } catch (err) {
        if (err && err.name === "AbortError") return;
        if (mgr.loadSeq !== seq) return;
        mgr.active2dInfo = "2D: 読込エラー";
        setMapPreviewPlaceholder("2d", "2D マップの読み込みに失敗しました", false);
        updateActiveMapMetaLine();
      }
    };

    await Promise.all([load3d(), load2d()]);
    resizeAllCanvases();
  }

  function renderMapList() {
    const mgr = state.system.mapMgr;
    const summaryEl = document.getElementById("mapmgr-summary");
    const listEl = document.getElementById("mapmgr-list");
    const prevScroll = listEl.scrollTop;

    if (!mgr.exists) {
      summaryEl.textContent = `Directory not found: ${mgr.resolvedDir}`;
      listEl.innerHTML = `<div class="topic-empty">ディレクトリが存在しません: ${mgr.resolvedDir}</div>`;
      updateMapMgrButtons();
      return;
    }

    summaryEl.textContent =
      `${mgr.resolvedDir}  |  ${mgr.maps.length} map(s) (${formatBytes(mgr.totalBytes)})  |  Free: ${mgr.diskFreeGb.toFixed(1)} / ${mgr.diskTotalGb.toFixed(1)} GB`;

    const q = mgr.search;
    listEl.innerHTML = "";
    const frag = document.createDocumentFragment();
    let visible = 0;

    for (const mp of mgr.maps) {
      if (q && !mp.name.toLowerCase().includes(q)) continue;
      visible++;

      const card = document.createElement("div");
      card.className = "map-card" + (mgr.selected.has(mp.name) ? " selected" : "") + (mgr.activeName === mp.name ? " viewing" : "");
      card.dataset.mapName = mp.name;

      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = mgr.selected.has(mp.name);
      cb.addEventListener("click", (e) => e.stopPropagation());
      cb.addEventListener("change", () => {
        if (cb.checked) mgr.selected.add(mp.name);
        else mgr.selected.delete(mp.name);
        card.classList.toggle("selected", cb.checked);
        updateMapMgrButtons();
      });

      const info = document.createElement("div");
      info.className = "bag-card-info";
      info.addEventListener("click", () => loadSavedMapPreview(mp));

      const title = document.createElement("div");
      title.className = "bag-card-title";

      const nameSpan = document.createElement("span");
      nameSpan.className = "bag-name";
      nameSpan.textContent = mp.name;
      title.appendChild(nameSpan);

      if (mp.has_3d) {
        const b3d = document.createElement("span");
        b3d.className = "bag-badge map-badge-3d";
        b3d.textContent = "3D PCD";
        title.appendChild(b3d);
      }
      if (mp.has_2d) {
        const b2d = document.createElement("span");
        b2d.className = "bag-badge map-badge-2d";
        b2d.textContent = "2D PGM";
        title.appendChild(b2d);
      }
      if (!mp.has_3d && !mp.has_2d) {
        const bEmpty = document.createElement("span");
        bEmpty.className = "bag-badge incomplete";
        bEmpty.textContent = "EMPTY";
        title.appendChild(bEmpty);
      }

      const meta = document.createElement("div");
      meta.className = "bag-meta";
      const resStr = mp.grid_resolution > 0 ? `<span>${mp.grid_resolution.toFixed(2)}m/px</span>` : "";
      meta.innerHTML = `<span class="bag-size">${formatBytes(mp.size_bytes)}</span>${resStr}<span>${mp.modified || "-"}</span>`;

      info.appendChild(title);
      info.appendChild(meta);

      const delBtn = document.createElement("button");
      delBtn.className = "mini-btn danger";
      delBtn.textContent = "Delete";
      delBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        openDeleteMapsModal([mp.name]);
      });

      card.appendChild(cb);
      card.appendChild(info);
      card.appendChild(delBtn);
      frag.appendChild(card);
    }

    if (visible === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = mgr.maps.length === 0 ? "このディレクトリに保存済みマップはありません。" : "条件に一致するマップがありません。";
      listEl.appendChild(empty);
    } else {
      listEl.appendChild(frag);
    }
    listEl.scrollTop = prevScroll;
    updateMapMgrButtons();
  }

  function setMapPreviewMode(mode) {
    state.system.mapMgr.previewMode = mode;
    document.getElementById("mapmgr-preview-grid").dataset.mode = mode;
    document.querySelectorAll("[data-map-mode]").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.mapMode === mode);
    });
    requestAnimationFrame(() => {
      savedMapScene3D.resize();
      savedMapGrid2D.resize();
      if (savedMapGrid2D.meta) savedMapGrid2D.fitToView();
    });
  }

  function openDeleteMapsModal(names) {
    if (!names || names.length === 0) return;
    const mgr = state.system.mapMgr;
    mgr.pendingDeleteNames = names.slice();
    const byName = new Map(mgr.maps.map((m) => [m.name, m]));
    let totalBytes = 0;
    const lines = names.map((n) => {
      const m = byName.get(n);
      if (m) totalBytes += m.size_bytes;
      const tags = m ? [m.has_3d ? "3D" : "", m.has_2d ? "2D" : ""].filter(Boolean).join("+") || "empty" : "?";
      return `• ${n} [${tags}] (${m ? formatBytes(m.size_bytes) : "?"})`;
    });
    document.getElementById("delmap-warn-text").textContent =
      `${names.length} 件の保存済みマップ（合計 ${formatBytes(totalBytes)}）を完全に削除しますか？`;
    document.getElementById("delmap-target-list").textContent = lines.join("\n");
    document.getElementById("btn-delmap-confirm").disabled = false;
    document.getElementById("modal-delete-maps").classList.remove("hidden");
  }

  function closeDeleteMapsModal() {
    document.getElementById("modal-delete-maps").classList.add("hidden");
    state.system.mapMgr.pendingDeleteNames = [];
  }

  document.getElementById("btn-mapmgr-refresh").addEventListener("click", requestMapList);
  document.getElementById("mapmgr-dir-input").addEventListener("keydown", (e) => {
    if (e.key === "Enter") requestMapList();
  });
  document.getElementById("mapmgr-search").addEventListener("input", (e) => {
    state.system.mapMgr.search = e.target.value.toLowerCase();
    renderMapList();
  });
  document.getElementById("btn-mapmgr-select-all").addEventListener("click", () => {
    const mgr = state.system.mapMgr;
    const q = mgr.search;
    for (const m of mgr.maps) {
      if (q && !m.name.toLowerCase().includes(q)) continue;
      mgr.selected.add(m.name);
    }
    renderMapList();
  });
  document.getElementById("btn-mapmgr-clear-sel").addEventListener("click", () => {
    state.system.mapMgr.selected.clear();
    renderMapList();
  });
  document.getElementById("btn-mapmgr-delete-selected").addEventListener("click", () => {
    openDeleteMapsModal(Array.from(state.system.mapMgr.selected));
  });

  document.querySelectorAll("[data-map-mode]").forEach((btn) => {
    btn.addEventListener("click", () => setMapPreviewMode(btn.dataset.mapMode));
  });

  document.getElementById("mapview-pt-size").addEventListener("input", (e) => {
    const sz = parseFloat(e.target.value) || 2.5;
    state.system.mapMgr.pointSize = sz;
    savedMapScene3D.preview.pointSize = sz;
  });

  document.getElementById("mapview-overlay-2d").addEventListener("change", (e) => {
    state.system.mapMgr.show2dOverlay = e.target.checked;
    savedMapScene3D.preview.showGrid2d = e.target.checked;
  });

  document.getElementById("btn-mapview-fit").addEventListener("click", () => {
    savedMapScene3D.resetCamera();
    savedMapGrid2D.fitToView();
  });

  document.getElementById("btn-mapview-delete-active").addEventListener("click", () => {
    if (state.system.mapMgr.activeName) {
      openDeleteMapsModal([state.system.mapMgr.activeName]);
    }
  });

  document.getElementById("btn-delmap-close").addEventListener("click", closeDeleteMapsModal);
  document.getElementById("btn-delmap-cancel").addEventListener("click", closeDeleteMapsModal);
  document.getElementById("modal-delete-maps").addEventListener("click", (e) => {
    if (e.target.id === "modal-delete-maps") closeDeleteMapsModal();
  });
  document.getElementById("btn-delmap-confirm").addEventListener("click", () => {
    const names = state.system.mapMgr.pendingDeleteNames;
    if (!names || names.length === 0) return;
    document.getElementById("btn-delmap-confirm").disabled = true;
    sendServerAction("map_delete", {
      dir: state.system.mapMgr.dir,
      names,
      confirm: true,
    });
  });

  // Draggable vertical splitter for Maps sidebar
  (() => {
    const splitter = document.getElementById("mapmgr-splitter");
    const sidebar = document.getElementById("mapmgr-list");
    const wsEl = document.getElementById("mapmgr-workspace");
    if (!splitter || !sidebar || !wsEl) return;
    let dragging = false;
    splitter.addEventListener("mousedown", (e) => {
      e.preventDefault();
      dragging = true;
      splitter.classList.add("dragging");
    });
    window.addEventListener("mousemove", (e) => {
      if (!dragging) return;
      const rect = wsEl.getBoundingClientRect();
      const w = Math.max(210, Math.min(rect.width * 0.6, e.clientX - rect.left));
      sidebar.style.width = `${Math.round(w)}px`;
      savedMapScene3D.resize();
      savedMapGrid2D.resize();
    });
    window.addEventListener("mouseup", () => {
      if (!dragging) return;
      dragging = false;
      splitter.classList.remove("dragging");
      savedMapScene3D.resize();
      savedMapGrid2D.resize();
    });
  })();

  // =========================================================================
  // 8.7 Manage Sub-tabs & YAML Parameter Editor
  // =========================================================================
  function activateManageSubtab(subtab) {
    state.system.manageSubtab = subtab;
    document.querySelectorAll(".manage-subtab").forEach((el) => {
      el.classList.toggle("active", el.dataset.subtab === subtab);
    });
    document.getElementById("manage-panel-maps").classList.toggle("active", subtab === "maps");
    document.getElementById("manage-panel-bags").classList.toggle("active", subtab === "bags");
    document.getElementById("manage-panel-params").classList.toggle("active", subtab === "params");
    document.getElementById("manage-panel-sensors").classList.toggle("active", subtab === "sensors");

    if (subtab === "maps") {
      requestMapList();
      requestAnimationFrame(() => {
        savedMapScene3D.resize();
        savedMapGrid2D.resize();
      });
    } else if (subtab === "bags") {
      requestRosbagList();
    } else if (subtab === "params") {
      requestConfigList(false);
    } else if (subtab === "sensors") {
      renderDiagnosticsPanel();
    }
  }

  // =========================================================================
  // 8.8 Sensor Diagnostics (/diagnostics) - 3D Pill & Manage Detail Panel
  // =========================================================================
  function diagLevelKey(level) {
    if (level === 2) return "ERROR";
    if (level === 1) return "WARN";
    if (level === 3) return "STALE";
    return "OK";
  }

  function diagLevelClass(level) {
    if (level === 2) return "error";
    if (level === 1) return "warn";
    if (level === 3) return "stale";
    return "ok";
  }

  function diagSeverityRank(level) {
    // Higher priority first: ERROR (0) -> WARN (1) -> STALE (2) -> OK (3)
    if (level === 2) return 0;
    if (level === 1) return 1;
    if (level === 3) return 2;
    return 3;
  }

  function shortSensorLabel(item) {
    const hw = (item.hardware_id || "").trim();
    if (hw) return hw;
    const raw = (item.name || "sensor").trim();
    const colon = raw.indexOf(":");
    if (colon > 0) return raw.slice(0, colon).trim();
    return raw;
  }

  function handleDiagnostics(msg) {
    const diag = state.system.diag;
    diag.items = Array.isArray(msg.items) ? msg.items : [];
    if (typeof msg.stale_timeout_sec === "number") {
      diag.staleTimeoutSec = msg.stale_timeout_sec;
    }
    updateSensorStatusIndicators();
    if (state.activeTab === "manage" && state.system.manageSubtab === "sensors") {
      renderDiagnosticsPanel();
    }
  }

  function updateSensorStatusIndicators() {
    const items = state.system.diag.items;
    const pill = document.getElementById("sensor-status-pill");
    const pillText = document.getElementById("sensor-pill-text");
    const subDot = document.getElementById("dot-subtab-sensors");
    if (!pill || !pillText) return;

    pill.classList.remove("waiting", "ok", "warn", "error", "stale");
    if (subDot) subDot.className = "mini-dot";

    if (items.length === 0) {
      pill.classList.add("waiting");
      pillText.textContent = "Sensors: --";
      pill.title = "/diagnostics 待機中（クリックで詳細を表示）";
      return;
    }

    const errors = items.filter((it) => it.level === 2);
    const warns  = items.filter((it) => it.level === 1);
    const stales = items.filter((it) => it.level === 3);

    if (errors.length > 0) {
      const first = errors[0];
      const lbl = shortSensorLabel(first);
      const extra = errors.length > 1 ? ` 他${errors.length - 1}件` : "";
      pill.classList.add("error");
      pillText.textContent = `${lbl}${extra}: ERROR`;
      pill.title = errors.map((e) => `[ERROR] ${e.name}: ${e.message || "Error"}`).join("\n");
      if (subDot) subDot.classList.add("hot");
    } else if (warns.length > 0) {
      const first = warns[0];
      const lbl = shortSensorLabel(first);
      const extra = warns.length > 1 ? ` 他${warns.length - 1}件` : "";
      pill.classList.add("warn");
      pillText.textContent = `${lbl}${extra}: WARN`;
      pill.title = warns.map((w) => `[WARN] ${w.name}: ${w.message || "Warning"}`).join("\n");
      if (subDot) subDot.classList.add("warn");
    } else if (stales.length > 0) {
      const first = stales[0];
      const lbl = shortSensorLabel(first);
      const extra = stales.length > 1 ? ` 他${stales.length - 1}件` : "";
      pill.classList.add("stale");
      pillText.textContent = `${lbl}${extra}: STALE`;
      pill.title = stales.map((s) => `[STALE] ${s.name} (${Number(s.age_sec || 0).toFixed(1)}s ago)`).join("\n");
      if (subDot) subDot.classList.add("stale");
    } else {
      pill.classList.add("ok");
      pillText.textContent = `Sensors OK (${items.length})`;
      pill.title = `全 ${items.length} センサー正常（クリックで詳細を表示）`;
      if (subDot) subDot.classList.add("ok-blue");
    }
  }

  function renderDiagnosticsPanel() {
    const diag = state.system.diag;
    const summaryEl = document.getElementById("diag-summary");
    const listEl = document.getElementById("diag-list");
    if (!summaryEl || !listEl) return;

    const prevScroll = listEl.scrollTop;
    const items = diag.items;

    let cntOk = 0, cntWarn = 0, cntErr = 0, cntStale = 0;
    for (const it of items) {
      if (it.level === 2) cntErr++;
      else if (it.level === 1) cntWarn++;
      else if (it.level === 3) cntStale++;
      else cntOk++;
    }

    if (items.length === 0) {
      summaryEl.textContent = "Waiting for /diagnostics topic...";
      listEl.innerHTML = `<div class="topic-empty">/diagnostics トピックからのメッセージを待機しています...</div>`;
      return;
    }

    summaryEl.textContent =
      `${items.length} sensor(s)  |  OK: ${cntOk}  |  WARN: ${cntWarn}  |  ERROR: ${cntErr}  |  STALE: ${cntStale}`;

    const sorted = items.slice().sort((a, b) => {
      const r = diagSeverityRank(a.level) - diagSeverityRank(b.level);
      if (r !== 0) return r;
      return (a.name || "").localeCompare(b.name || "");
    });

    const q = diag.search;
    const lvlFilter = diag.filterLevel;
    listEl.innerHTML = "";
    const frag = document.createDocumentFragment();
    let visible = 0;

    for (const it of sorted) {
      const lKey = diagLevelKey(it.level);
      if (lvlFilter !== "ALL" && lKey !== lvlFilter) continue;
      if (q) {
        const kvHay = Array.isArray(it.values) ? it.values.map((kv) => `${kv.k} ${kv.v}`).join(" ") : "";
        const hay = `${it.name || ""} ${it.hardware_id || ""} ${it.message || ""} ${lKey} ${kvHay}`.toLowerCase();
        if (!hay.includes(q)) continue;
      }
      visible++;

      const cls = diagLevelClass(it.level);
      const card = document.createElement("div");
      card.className = `diag-card ${cls}`;

      const head = document.createElement("div");
      head.className = "diag-card-head";

      const title = document.createElement("div");
      title.className = "diag-card-title";

      const badge = document.createElement("span");
      badge.className = `diag-level-badge ${cls}`;
      badge.textContent = lKey;
      title.appendChild(badge);

      const nameEl = document.createElement("span");
      nameEl.className = "diag-name";
      nameEl.textContent = it.name || "(unnamed)";
      title.appendChild(nameEl);

      if (it.hardware_id) {
        const hwEl = document.createElement("span");
        hwEl.className = "diag-hwid";
        hwEl.textContent = it.hardware_id;
        title.appendChild(hwEl);
      }

      const ageEl = document.createElement("span");
      ageEl.className = "diag-age";
      const ageVal = Number(it.age_sec) || 0;
      ageEl.textContent = it.stale ? `STALE (${ageVal.toFixed(1)}s ago)` : `${ageVal.toFixed(1)}s ago`;

      head.appendChild(title);
      head.appendChild(ageEl);
      card.appendChild(head);

      const msgText = (it.message || "").trim();
      if (msgText || it.level !== 0) {
        const msgEl = document.createElement("div");
        msgEl.className = "diag-msg";
        msgEl.textContent = msgText || (it.stale ? "No recent diagnostics update." : lKey);
        card.appendChild(msgEl);
      }

      if (Array.isArray(it.values) && it.values.length > 0) {
        const grid = document.createElement("div");
        grid.className = "diag-kv-grid";
        for (const kv of it.values) {
          const row = document.createElement("div");
          row.className = "diag-kv-row";
          const kEl = document.createElement("span");
          kEl.className = "diag-kv-key";
          kEl.textContent = kv.k || "";
          kEl.title = kv.k || "";
          const vEl = document.createElement("span");
          vEl.className = "diag-kv-val";
          vEl.textContent = kv.v || "";
          row.appendChild(kEl);
          row.appendChild(vEl);
          grid.appendChild(row);
        }
        card.appendChild(grid);
      }

      frag.appendChild(card);
    }

    if (visible === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = "条件に一致するセンサー情報がありません。";
      listEl.appendChild(empty);
    } else {
      listEl.appendChild(frag);
    }
    listEl.scrollTop = prevScroll;
  }

  document.querySelectorAll("#diag-level-filters .filter-chip").forEach((chip) => {
    chip.addEventListener("click", () => {
      state.system.diag.filterLevel = chip.dataset.diagLevel || "ALL";
      document.querySelectorAll("#diag-level-filters .filter-chip").forEach((c) => c.classList.toggle("active", c === chip));
      renderDiagnosticsPanel();
    });
  });

  document.getElementById("diag-search").addEventListener("input", (e) => {
    state.system.diag.search = e.target.value.toLowerCase();
    renderDiagnosticsPanel();
  });

  document.getElementById("btn-diag-clear").addEventListener("click", () => {
    sendServerAction("diagnostics_clear", {});
  });

  document.querySelectorAll(".manage-subtab").forEach((btn) => {
    btn.addEventListener("click", () => activateManageSubtab(btn.dataset.subtab));
  });

  function requestConfigList(showToastOnDone, forceSendDir = false) {
    const cfg = state.system.cfgMgr;
    const dirInput = document.getElementById("cfg-dir-input");
    if (!cfg.dirInitialized) {
      const savedDir = localStorage.getItem("simple_slam_config_dir") || "";
      if (savedDir) dirInput.value = savedDir;
      cfg.dirInitialized = true;
    }
    const dir = (dirInput.value || "").trim();
    cfg.showListToast = Boolean(showToastOnDone);
    if (dir || forceSendDir) {
      sendServerAction("config_list", { config_dir: dir });
    } else {
      sendServerAction("config_list", {});
    }
  }

  function requestConfigRead(relFile) {
    if (!relFile) return;
    state.system.cfgMgr.activeFile = relFile;
    localStorage.setItem("simple_slam_config_file", relFile);
    sendServerAction("config_read", { file: relFile });
  }

  function handleConfigList(msg) {
    const cfg = state.system.cfgMgr;
    const dirInput = document.getElementById("cfg-dir-input");
    if (!dirInput.value && msg.config_dir && !localStorage.getItem("simple_slam_config_dir")) {
      dirInput.value = msg.config_dir;
    }

    cfg.files = Array.isArray(msg.files) ? msg.files : [];
    const sel = document.getElementById("cfg-file-select");
    const prev = cfg.activeFile || sel.value || localStorage.getItem("simple_slam_config_file") || "";
    sel.innerHTML = "";

    if (cfg.files.length === 0) {
      const opt = document.createElement("option");
      opt.value = "";
      opt.textContent = "(No YAML files found)";
      sel.appendChild(opt);
      document.getElementById("cfg-summary").textContent = "No YAML files found in config directory.";
      document.getElementById("cfg-form-list").innerHTML = `<div class="topic-empty">YAML ファイルが見つかりません。</div>`;
      return;
    }

    let matched = false;
    for (const f of cfg.files) {
      const opt = document.createElement("option");
      opt.value = f.rel_path;
      opt.textContent = f.rel_path;
      if (f.rel_path === prev) matched = true;
      sel.appendChild(opt);
    }
    if (matched) {
      sel.value = prev;
    } else {
      const preferred = cfg.files.find((f) => f.rel_path === "3D/lio_odometry_param.yaml") || cfg.files[0];
      sel.value = preferred.rel_path;
    }
    requestConfigRead(sel.value);
  }

  function handleConfigData(msg) {
    const cfg = state.system.cfgMgr;
    cfg.activeFile = msg.file || cfg.activeFile;
    cfg.fullPath = msg.full_path || "";
    cfg.params = Array.isArray(msg.params) ? msg.params : [];
    cfg.draftValues.clear();
    cfg.rawOriginal = typeof msg.raw === "string" ? msg.raw : "";
    cfg.rawDraft = cfg.rawOriginal;

    document.getElementById("cfg-raw-editor").value = cfg.rawOriginal;
    renderCfgParams();
    updateCfgSaveButtons();
  }

  function getModifiedParams() {
    const cfg = state.system.cfgMgr;
    const changes = [];
    for (const p of cfg.params) {
      if (cfg.draftValues.has(p.key)) {
        const draft = cfg.draftValues.get(p.key);
        if (draft !== p.value) {
          changes.push({ key: p.key, value: draft, orig: p.value });
        }
      }
    }
    return changes;
  }

  function updateCfgSaveButtons() {
    const cfg = state.system.cfgMgr;
    const saveBtn = document.getElementById("btn-cfg-save");
    const discBtn = document.getElementById("btn-cfg-discard");
    const summaryEl = document.getElementById("cfg-summary");
    const slamNote = state.system.slam.running ? "  |  ※反映には SLAM 再起動が必要" : "";

    if (cfg.mode === "raw") {
      const dirty = cfg.rawDraft !== cfg.rawOriginal;
      saveBtn.disabled = !dirty || !cfg.activeFile;
      discBtn.disabled = !dirty;
      saveBtn.textContent = dirty ? "Save Raw YAML *" : "Save Raw YAML";
      summaryEl.textContent = `${cfg.fullPath || cfg.activeFile}  |  Raw YAML mode${dirty ? " (unsaved)" : ""}${slamNote}`;
    } else {
      const changes = getModifiedParams();
      saveBtn.disabled = changes.length === 0 || !cfg.activeFile;
      discBtn.disabled = changes.length === 0;
      saveBtn.textContent = changes.length > 0 ? `Save Changes (${changes.length})` : "Save Changes";
      summaryEl.textContent =
        `${cfg.fullPath || cfg.activeFile}  |  ${cfg.params.length} params` +
        (changes.length > 0 ? `  |  ${changes.length} modified` : "") +
        slamNote;
    }
  }

  function setCfgMode(mode) {
    const cfg = state.system.cfgMgr;
    cfg.mode = mode;
    document.getElementById("btn-cfg-mode-form").classList.toggle("active", mode === "form");
    document.getElementById("btn-cfg-mode-raw").classList.toggle("active", mode === "raw");
    document.getElementById("cfg-form-list").classList.toggle("hidden", mode !== "form");
    document.getElementById("cfg-raw-wrap").classList.toggle("hidden", mode !== "raw");
    updateCfgSaveButtons();
  }

  function renderCfgParams() {
    const cfg = state.system.cfgMgr;
    const listEl = document.getElementById("cfg-form-list");
    const q = cfg.search;
    listEl.innerHTML = "";

    const frag = document.createDocumentFragment();
    let visible = 0;

    for (const p of cfg.params) {
      if (q) {
        const hay = `${p.display_key} ${p.key} ${p.comment} ${p.value}`.toLowerCase();
        if (!hay.includes(q)) continue;
      }
      visible++;

      const curDraft = cfg.draftValues.has(p.key) ? cfg.draftValues.get(p.key) : p.value;
      const isMod = curDraft !== p.value;

      const card = document.createElement("div");
      card.className = "param-card" + (isMod ? " modified" : "");

      const info = document.createElement("div");
      info.className = "param-info";

      const keyRow = document.createElement("div");
      keyRow.className = "param-key-row";
      const keySpan = document.createElement("span");
      keySpan.className = "param-key";
      keySpan.textContent = p.display_key;
      const typeBadge = document.createElement("span");
      typeBadge.className = "param-type-badge";
      typeBadge.textContent = `${p.value_type} · L${p.line}`;
      keyRow.appendChild(keySpan);
      keyRow.appendChild(typeBadge);
      info.appendChild(keyRow);

      const curSpan = document.createElement("div");
      curSpan.className = "param-current";
      curSpan.textContent = isMod ? `現在値: ${p.raw_value}  →  変更後: ${curDraft}` : `現在値: ${p.raw_value}`;
      info.appendChild(curSpan);

      if (p.comment) {
        const cmt = document.createElement("div");
        cmt.className = "param-comment";
        cmt.textContent = p.comment;
        info.appendChild(cmt);
      }

      const ctrl = document.createElement("div");
      ctrl.className = "param-control";

      const revertBtn = document.createElement("button");
      revertBtn.className = "mini-btn";
      revertBtn.textContent = "↩";
      revertBtn.title = "Revert to current saved value";
      revertBtn.disabled = !isMod;

      const applyDraft = (newVal) => {
        if (newVal === p.value) {
          cfg.draftValues.delete(p.key);
        } else {
          cfg.draftValues.set(p.key, newVal);
        }
        const modNow = newVal !== p.value;
        card.classList.toggle("modified", modNow);
        curSpan.textContent = modNow ? `現在値: ${p.raw_value}  →  変更後: ${newVal}` : `現在値: ${p.raw_value}`;
        revertBtn.disabled = !modNow;
        updateCfgSaveButtons();
      };

      if (p.value_type === "bool") {
        const lbl = document.createElement("label");
        lbl.className = "param-bool-wrap";
        const cb = document.createElement("input");
        cb.type = "checkbox";
        cb.checked = curDraft.toLowerCase() === "true";
        const txt = document.createElement("span");
        txt.textContent = cb.checked ? "true" : "false";
        cb.addEventListener("change", () => {
          const v = cb.checked ? "true" : "false";
          txt.textContent = v;
          applyDraft(v);
        });
        revertBtn.addEventListener("click", () => {
          cb.checked = p.value.toLowerCase() === "true";
          txt.textContent = cb.checked ? "true" : "false";
          applyDraft(p.value);
        });
        lbl.appendChild(cb);
        lbl.appendChild(txt);
        ctrl.appendChild(lbl);
      } else {
        const inp = document.createElement("input");
        inp.className = "param-input";
        inp.type = (p.value_type === "int" || p.value_type === "float") ? "text" : "text";
        if (p.value_type === "int" || p.value_type === "float") {
          inp.inputMode = "decimal";
        }
        inp.value = curDraft;
        inp.addEventListener("input", () => applyDraft(inp.value));
        revertBtn.addEventListener("click", () => {
          inp.value = p.value;
          applyDraft(p.value);
        });
        ctrl.appendChild(inp);
      }

      ctrl.appendChild(revertBtn);
      card.appendChild(info);
      card.appendChild(ctrl);
      frag.appendChild(card);
    }

    if (visible === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = cfg.params.length === 0 ? "編集可能なパラメータが見つかりません。" : "条件に一致するパラメータがありません。";
      listEl.appendChild(empty);
    } else {
      listEl.appendChild(frag);
    }
    updateCfgSaveButtons();
  }

  document.getElementById("cfg-file-select").addEventListener("change", (e) => {
    requestConfigRead(e.target.value);
  });

  document.getElementById("btn-cfg-reload").addEventListener("click", () => {
    const file = document.getElementById("cfg-file-select").value;
    if (file) requestConfigRead(file);
    else requestConfigList(true);
  });

  function applyConfigDir() {
    const dir = (document.getElementById("cfg-dir-input").value || "").trim();
    if (dir) localStorage.setItem("simple_slam_config_dir", dir);
    else localStorage.removeItem("simple_slam_config_dir");
    requestConfigList(true, true);
  }
  document.getElementById("btn-cfg-apply-dir").addEventListener("click", applyConfigDir);
  document.getElementById("cfg-dir-input").addEventListener("keydown", (e) => {
    if (e.key === "Enter") applyConfigDir();
  });

  document.getElementById("cfg-search").addEventListener("input", (e) => {
    state.system.cfgMgr.search = e.target.value.toLowerCase();
    renderCfgParams();
  });

  document.getElementById("btn-cfg-mode-form").addEventListener("click", () => setCfgMode("form"));
  document.getElementById("btn-cfg-mode-raw").addEventListener("click", () => setCfgMode("raw"));

  document.getElementById("cfg-raw-editor").addEventListener("input", (e) => {
    state.system.cfgMgr.rawDraft = e.target.value;
    updateCfgSaveButtons();
  });

  document.getElementById("btn-cfg-discard").addEventListener("click", () => {
    const cfg = state.system.cfgMgr;
    if (cfg.mode === "raw") {
      cfg.rawDraft = cfg.rawOriginal;
      document.getElementById("cfg-raw-editor").value = cfg.rawOriginal;
      updateCfgSaveButtons();
    } else {
      cfg.draftValues.clear();
      renderCfgParams();
    }
  });

  document.getElementById("btn-cfg-save").addEventListener("click", () => {
    const cfg = state.system.cfgMgr;
    if (!cfg.activeFile) return;

    document.getElementById("btn-cfg-save").disabled = true;
    if (cfg.mode === "raw") {
      sendServerAction("config_save_raw", { file: cfg.activeFile, raw: cfg.rawDraft });
    } else {
      const changes = getModifiedParams();
      if (changes.length === 0) return;
      sendServerAction("config_save_params", {
        file: cfg.activeFile,
        keys: changes.map((c) => c.key),
        values: changes.map((c) => c.value),
      });
    }
  });

  let lastFpsVal = 0;

  function updateHudSummary() {
    const cpuPart = state.system.metrics ? `CPU ${Math.round(state.system.metrics.cpu)}% • ` : "";
    document.getElementById("hud-summary").textContent =
      `${cpuPart}(${state.robotPos[0].toFixed(1)}, ${state.robotPos[1].toFixed(1)}) • G:${state.counts.global} • ${lastFpsVal}fps`;
  }

  function updateTelemetryHud() {
    document.getElementById("stat-tf").textContent = state.tfSource;
    document.getElementById("stat-pos").textContent =
      `${state.robotPos[0].toFixed(2)}, ${state.robotPos[1].toFixed(2)}, ${state.robotPos[2].toFixed(2)}`;
    document.getElementById("stat-yaw").textContent = `${((state.robotYaw * 180) / Math.PI).toFixed(1)}°`;
    document.getElementById("stat-pts").textContent =
      `G:${state.counts.global} / L:${state.counts.local} / C:${state.counts.current}`;
    updateHudSummary();
  }

  function connectWebSocket() {
    if (reconnectTimer) {
      clearTimeout(reconnectTimer);
      reconnectTimer = null;
    }
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    const url = `${proto}//${location.host}/ws`;
    setConnStatus("connecting");

    ws = new WebSocket(url);
    ws.binaryType = "arraybuffer";

    ws.onopen = () => setConnStatus("connected");
    ws.onmessage = (ev) => {
      if (ev.data instanceof ArrayBuffer) {
        handleBinaryFrame(ev.data);
      } else if (typeof ev.data === "string") {
        handleTextFrame(ev.data);
      }
    };
    ws.onerror = () => ws.close();
    ws.onclose = () => {
      setConnStatus("disconnected");
      reconnectTimer = setTimeout(connectWebSocket, 1500);
    };
  }

  // =========================================================================
  // 9. Animation Loop
  // =========================================================================
  let frameCount = 0;
  let lastFpsTime = performance.now();

  function tick(now) {
    if (state.activeTab === "global") {
      globalScene.render();
    } else if (state.activeTab === "local") {
      localScene.render();
    } else if (state.activeTab === "split") {
      globalScene.render();
      localScene.render();
    } else if (state.activeTab === "grid") {
      grid2d.render();
    } else if (state.activeTab === "manage" && state.system.manageSubtab === "maps") {
      const mode = state.system.mapMgr.previewMode;
      if (mode !== "2d") savedMapScene3D.render();
      if (mode !== "3d") savedMapGrid2D.render();
    }

    frameCount++;
    if (now - lastFpsTime >= 1000) {
      const fps = Math.round((frameCount * 1000) / (now - lastFpsTime));
      lastFpsVal = fps;
      document.getElementById("stat-fps").textContent = `${fps} fps (${state.clients} cl)`;
      updateHudSummary();
      frameCount = 0;
      lastFpsTime = now;
    }

    requestAnimationFrame(tick);
  }

  // Boot
  buildViewTabs();
  buildClientButtons();
  initJskPieContainer("jsk-overlay");
  initJskPieContainer("sysmon-pies");
  // On small screens, hide control panel and collapse telemetry HUD by default to maximize 3D space
  if (window.innerWidth <= 800) {
    document.getElementById("controls-panel").classList.add("hidden");
    document.getElementById("hud-telemetry").classList.add("compact");
    refreshClientButtons();
  }
  connectWebSocket();
  requestAnimationFrame(tick);
})();
