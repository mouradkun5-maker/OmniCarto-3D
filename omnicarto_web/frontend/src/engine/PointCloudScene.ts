import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import {
  BinaryMsgType,
  type DecodedBinaryFrame,
} from "../services/binaryDecoder";
import type {
  CameraMode,
  LayerSettings,
  RelocDragSelection,
  TelemetrySnapshot,
} from "../types/studio";
import {
  RAD2DEG,
  SENSOR_PALETTE_RGB,
  writeTurboColor,
} from "../utils/math";
import {
  deltaEulerDegToQuat,
  quatToRotMat3,
  type ExtrinsicDelta6DoF,
} from "../utils/extrinsics";

export interface Box3Bounds {
  minX: number;
  minY: number;
  minZ: number;
  maxX: number;
  maxY: number;
  maxZ: number;
}

const MAX_PRIOR_MAP_POINTS = 300_000;
const MAX_GLOBAL_MAP_POINTS = 300_000;
const MAX_CURRENT_SCAN_POINTS = 50_000;
const MAX_TRAJECTORY_POINTS = 20_000;

export interface RenderStats {
  fps: number;
  renderedPoints: number;
  scanPoints: number;
  globalMapPoints: number;
  priorMapPoints: number;
}

export interface WebGLDebugStats extends RenderStats {
  geometries: number;
  textures: number;
  contextLostCount: number;
}

export interface PointCloudSceneCallbacks {
  onStats?: (stats: RenderStats) => void;
  onRelocPreview?: (preview: { x: number; y: number; yawDeg: number } | null) => void;
  onRelocConfirmReady?: (selection: RelocDragSelection) => void;
}

/**
 * Imperative, zero-GC Three.js 3D point cloud engine (ROS ENU Z-up coordinate system).
 * Pre-allocates fixed-size GPU Float32Array BufferAttributes so high-rate SoA WebSocket frames
 * never allocate large typed arrays or trigger React re-renders.
 */
export class PointCloudScene {
  private readonly container: HTMLElement;
  private readonly callbacks: PointCloudSceneCallbacks;

  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene: THREE.Scene;
  private readonly camera: THREE.PerspectiveCamera;
  private readonly controls: OrbitControls;
  private readonly resizeObserver: ResizeObserver;

  // Pre-allocated GPU point cloud layers
  private readonly priorPos: Float32Array;
  private readonly priorGeo: THREE.BufferGeometry;
  private readonly priorMat: THREE.PointsMaterial;
  private readonly priorPoints: THREE.Points;
  private priorCount = 0;

  private readonly globalPos: Float32Array;
  private readonly globalCol: Float32Array;
  private readonly globalIntCache: Float32Array;
  private readonly globalGeo: THREE.BufferGeometry;
  private readonly globalMat: THREE.PointsMaterial;
  private readonly globalPoints: THREE.Points;
  private globalCount = 0;
  private globalHasInt = false;

  private readonly scanPos: Float32Array;
  private readonly scanRawPos: Float32Array;
  private readonly scanCol: Float32Array;
  private readonly scanSidCache: Uint8Array;
  private readonly scanGeo: THREE.BufferGeometry;
  private readonly scanMat: THREE.PointsMaterial;
  private readonly scanPoints: THREE.Points;
  private scanCount = 0;
  private scanHasSid = false;
  private latestScanSnapshot: {
    xyz: Float32Array;
    intensity: Float32Array | null;
    sensorId: Uint8Array | null;
    pointCount: number;
  } | null = null;

  // Optional 3D Crop Box (Map Studio) & Self-Occlusion Box (Config & Calib Studio)
  private readonly cropBoxGroup: THREE.Group;
  private readonly cropBoxMesh: THREE.Mesh;
  private readonly cropBoxWire: THREE.LineSegments;
  private cropBounds: Box3Bounds | null = null;

  private readonly occBoxGroup: THREE.Group;
  private readonly occBoxMesh: THREE.Mesh;
  private readonly occBoxWire: THREE.LineSegments;
  private occlusionBounds: Box3Bounds | null = null;
  private calibSensorId: number | null = null;
  private calibDelta: ExtrinsicDelta6DoF | null = null;
  private relocPlaneZOverride: number | null = null;

  // Pre-allocated trajectory line layers
  private readonly trajPos: Float32Array;
  private readonly trajGeo: THREE.BufferGeometry;
  private readonly trajLine: THREE.Line;

  private readonly gtPos: Float32Array;
  private readonly gtGeo: THREE.BufferGeometry;
  private readonly gtLine: THREE.Line;

  // Auxiliary visuals
  private readonly gridHelper: THREE.GridHelper;
  private readonly mapAxes: THREE.AxesHelper;
  private readonly robotGroup: THREE.Group;
  private readonly robotAxes: THREE.AxesHelper;
  private readonly degenArrow: THREE.ArrowHelper;

  // Click-and-drag relocalization tool visuals
  private readonly relocGroup: THREE.Group;
  private readonly relocRing: THREE.Mesh;
  private readonly relocArrow: THREE.ArrowHelper;
  private readonly raycaster = new THREE.Raycaster();
  private readonly groundPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
  private readonly tmpVecA = new THREE.Vector3();
  private readonly tmpVecB = new THREE.Vector3();
  private readonly tmpNdc = new THREE.Vector2();

  private relocPickActive = false;
  private isDraggingReloc = false;
  private relocAnchor = new THREE.Vector3();
  private relocYawRad = 0;

  // Camera & state tracking
  private cameraMode: CameraMode = "orbit";
  private readonly robotPosition = new THREE.Vector3();
  private readonly prevRobotPosition = new THREE.Vector3();
  private hasRobotPose = false;

  private layers: LayerSettings = {
    showGlobalMap: true,
    globalMapColorMode: "elevation",
    showPriorMap: true,
    showCurrentScan: true,
    currentScanColorMode: "sensor_id",
    showTrajectory: true,
    showGroundTruth: true,
    showTfAxes: true,
    showDegeneracyVector: true,
    showGrid: true,
    pointSize: 2.2,
  };

  private rafId: number | null = null;
  private disposed = false;
  private frameCounter = 0;
  private lastStatsTime = performance.now();
  private lastFps = 0;
  private contextLostCount = 0;

  constructor(container: HTMLElement, callbacks: PointCloudSceneCallbacks = {}) {
    this.container = container;
    this.callbacks = callbacks;

    const width = Math.max(1, container.clientWidth);
    const height = Math.max(1, container.clientHeight);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x090d12);

    // ROS ENU Z-up camera convention
    this.camera = new THREE.PerspectiveCamera(55, width / height, 0.1, 800);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(-18, -18, 16);

    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      powerPreference: "high-performance",
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(width, height);
    container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.maxDistance = 350;
    this.controls.target.set(0, 0, 0);

    // Ground grid lying on Z = 0 plane
    this.gridHelper = new THREE.GridHelper(120, 60, 0x1e293b, 0x131c28);
    this.gridHelper.rotation.x = Math.PI / 2;
    this.scene.add(this.gridHelper);

    // World map origin TF axes
    this.mapAxes = new THREE.AxesHelper(2.5);
    this.scene.add(this.mapAxes);

    // 1. Prior Map (300,000 pre-allocated points, muted slate-blue #64748B)
    this.priorPos = new Float32Array(MAX_PRIOR_MAP_POINTS * 3);
    this.priorGeo = new THREE.BufferGeometry();
    const priorPosAttr = new THREE.BufferAttribute(this.priorPos, 3);
    priorPosAttr.setUsage(THREE.DynamicDrawUsage);
    this.priorGeo.setAttribute("position", priorPosAttr);
    this.priorGeo.setDrawRange(0, 0);
    this.priorMat = new THREE.PointsMaterial({
      color: 0x64748b,
      size: 1.8,
      sizeAttenuation: false,
      transparent: true,
      opacity: 0.45,
      depthWrite: false,
    });
    this.priorPoints = new THREE.Points(this.priorGeo, this.priorMat);
    this.priorPoints.frustumCulled = false;
    this.scene.add(this.priorPoints);

    // 2. Global Map (300,000 pre-allocated points, vertex colors)
    this.globalPos = new Float32Array(MAX_GLOBAL_MAP_POINTS * 3);
    this.globalCol = new Float32Array(MAX_GLOBAL_MAP_POINTS * 3);
    this.globalIntCache = new Float32Array(MAX_GLOBAL_MAP_POINTS);
    this.globalGeo = new THREE.BufferGeometry();
    const globalPosAttr = new THREE.BufferAttribute(this.globalPos, 3);
    const globalColAttr = new THREE.BufferAttribute(this.globalCol, 3);
    globalPosAttr.setUsage(THREE.DynamicDrawUsage);
    globalColAttr.setUsage(THREE.DynamicDrawUsage);
    this.globalGeo.setAttribute("position", globalPosAttr);
    this.globalGeo.setAttribute("color", globalColAttr);
    this.globalGeo.setDrawRange(0, 0);
    this.globalMat = new THREE.PointsMaterial({
      size: 2.0,
      sizeAttenuation: false,
      vertexColors: true,
    });
    this.globalPoints = new THREE.Points(this.globalGeo, this.globalMat);
    this.globalPoints.frustumCulled = false;
    this.scene.add(this.globalPoints);

    // 3. Robot frame group (`base_link`) + Current Scan (50,000 pre-allocated points)
    this.robotGroup = new THREE.Group();
    this.robotAxes = new THREE.AxesHelper(1.5);
    this.robotGroup.add(this.robotAxes);

    const chassisGeo = new THREE.BoxGeometry(0.7, 0.45, 0.25);
    const chassisMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      wireframe: true,
    });
    const chassis = new THREE.Mesh(chassisGeo, chassisMat);
    this.robotGroup.add(chassis);

    this.scanPos = new Float32Array(MAX_CURRENT_SCAN_POINTS * 3);
    this.scanRawPos = new Float32Array(MAX_CURRENT_SCAN_POINTS * 3);
    this.scanCol = new Float32Array(MAX_CURRENT_SCAN_POINTS * 3);
    this.scanSidCache = new Uint8Array(MAX_CURRENT_SCAN_POINTS);
    this.scanGeo = new THREE.BufferGeometry();
    const scanPosAttr = new THREE.BufferAttribute(this.scanPos, 3);
    const scanColAttr = new THREE.BufferAttribute(this.scanCol, 3);
    scanPosAttr.setUsage(THREE.DynamicDrawUsage);
    scanColAttr.setUsage(THREE.DynamicDrawUsage);
    this.scanGeo.setAttribute("position", scanPosAttr);
    this.scanGeo.setAttribute("color", scanColAttr);
    this.scanGeo.setDrawRange(0, 0);
    this.scanMat = new THREE.PointsMaterial({
      size: 2.6,
      sizeAttenuation: false,
      vertexColors: true,
    });
    this.scanPoints = new THREE.Points(this.scanGeo, this.scanMat);
    this.scanPoints.frustumCulled = false;
    this.robotGroup.add(this.scanPoints);

    this.scene.add(this.robotGroup);

    // 4. Trajectory & Ground Truth lines
    this.trajPos = new Float32Array(MAX_TRAJECTORY_POINTS * 3);
    this.trajGeo = new THREE.BufferGeometry();
    const trajAttr = new THREE.BufferAttribute(this.trajPos, 3);
    trajAttr.setUsage(THREE.DynamicDrawUsage);
    this.trajGeo.setAttribute("position", trajAttr);
    this.trajGeo.setDrawRange(0, 0);
    this.trajLine = new THREE.Line(
      this.trajGeo,
      new THREE.LineBasicMaterial({ color: 0x38bdf8 }),
    );
    this.trajLine.frustumCulled = false;
    this.scene.add(this.trajLine);

    this.gtPos = new Float32Array(MAX_TRAJECTORY_POINTS * 3);
    this.gtGeo = new THREE.BufferGeometry();
    const gtAttr = new THREE.BufferAttribute(this.gtPos, 3);
    gtAttr.setUsage(THREE.DynamicDrawUsage);
    this.gtGeo.setAttribute("position", gtAttr);
    this.gtGeo.setDrawRange(0, 0);
    this.gtLine = new THREE.Line(
      this.gtGeo,
      new THREE.LineBasicMaterial({ color: 0xfacc15 }),
    );
    this.gtLine.frustumCulled = false;
    this.scene.add(this.gtLine);

    // 5. Degeneracy warning 3D arrow (red #EF4444)
    this.degenArrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(0, 0, 0),
      3.5,
      0xef4444,
      0.8,
      0.45,
    );
    this.degenArrow.visible = false;
    this.scene.add(this.degenArrow);

    // 6. Interactive Relocalize Tool 3D reticle + green heading arrow (#10B981)
    this.relocGroup = new THREE.Group();
    const ringGeo = new THREE.RingGeometry(0.45, 0.6, 32);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0x10b981,
      side: THREE.DoubleSide,
    });
    this.relocRing = new THREE.Mesh(ringGeo, ringMat);
    this.relocArrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(0, 0, 0.05),
      2.5,
      0x10b981,
      0.65,
      0.38,
    );
    this.relocGroup.add(this.relocRing);
    this.relocGroup.add(this.relocArrow);
    this.relocGroup.visible = false;
    this.scene.add(this.relocGroup);

    // 7. Interactive 3D Crop Box (Map Studio - cyan translucent wireframe)
    this.cropBoxGroup = new THREE.Group();
    const unitBoxGeo = new THREE.BoxGeometry(1, 1, 1);
    this.cropBoxMesh = new THREE.Mesh(
      unitBoxGeo,
      new THREE.MeshBasicMaterial({
        color: 0x38bdf8,
        transparent: true,
        opacity: 0.12,
        depthWrite: false,
      }),
    );
    this.cropBoxWire = new THREE.LineSegments(
      new THREE.EdgesGeometry(unitBoxGeo),
      new THREE.LineBasicMaterial({ color: 0x38bdf8 }),
    );
    this.cropBoxGroup.add(this.cropBoxMesh);
    this.cropBoxGroup.add(this.cropBoxWire);
    this.cropBoxGroup.visible = false;
    this.scene.add(this.cropBoxGroup);

    // 8. Self-Occlusion Box (Config & Calib - red translucent box attached to base_link)
    this.occBoxGroup = new THREE.Group();
    const occUnitGeo = new THREE.BoxGeometry(1, 1, 1);
    this.occBoxMesh = new THREE.Mesh(
      occUnitGeo,
      new THREE.MeshBasicMaterial({
        color: 0xef4444,
        transparent: true,
        opacity: 0.22,
        depthWrite: false,
      }),
    );
    this.occBoxWire = new THREE.LineSegments(
      new THREE.EdgesGeometry(occUnitGeo),
      new THREE.LineBasicMaterial({ color: 0xef4444 }),
    );
    this.occBoxGroup.add(this.occBoxMesh);
    this.occBoxGroup.add(this.occBoxWire);
    this.occBoxGroup.visible = false;
    this.robotGroup.add(this.occBoxGroup);

    // Bind pointer & WebGL context-loss events
    const dom = this.renderer.domElement;
    dom.addEventListener("pointerdown", this.onPointerDown);
    dom.addEventListener("pointermove", this.onPointerMove);
    dom.addEventListener("pointerup", this.onPointerUp);
    dom.addEventListener("webglcontextlost", this.onContextLost);

    // Responsive ResizeObserver
    this.resizeObserver = new ResizeObserver(() => this.handleResize());
    this.resizeObserver.observe(this.container);

    this.applyLayers(this.layers);
    this.startLoop();
  }

  public applyLayers(next: LayerSettings): void {
    const prevGlobalMode = this.layers.globalMapColorMode;
    const prevScanMode = this.layers.currentScanColorMode;
    this.layers = { ...next };

    this.globalPoints.visible = next.showGlobalMap;
    this.priorPoints.visible = next.showPriorMap;
    this.scanPoints.visible = next.showCurrentScan;
    this.trajLine.visible = next.showTrajectory;
    this.gtLine.visible = next.showGroundTruth;
    this.mapAxes.visible = next.showTfAxes;
    this.robotAxes.visible = next.showTfAxes;
    this.gridHelper.visible = next.showGrid;
    if (!next.showDegeneracyVector) {
      this.degenArrow.visible = false;
    }

    this.globalMat.size = next.pointSize;
    this.priorMat.size = Math.max(1.2, next.pointSize * 0.85);
    this.scanMat.size = next.pointSize * 1.25;

    if (prevGlobalMode !== next.globalMapColorMode && this.globalCount > 0) {
      this.recolorGlobalMap();
    }
    if (prevScanMode !== next.currentScanColorMode && this.scanCount > 0) {
      this.recolorCurrentScan();
    }
  }

  public setCameraMode(mode: CameraMode): void {
    this.cameraMode = mode;
    if (mode === "topdown") {
      const target = this.hasRobotPose ? this.robotPosition : new THREE.Vector3();
      this.controls.target.copy(target);
      this.camera.position.set(target.x, target.y - 0.01, target.z + 45);
      this.controls.update();
    }
  }

  public resetView(): void {
    this.cameraMode = "orbit";
    const target = this.hasRobotPose ? this.robotPosition : new THREE.Vector3();
    this.controls.target.copy(target);
    this.camera.position.set(target.x - 18, target.y - 18, target.z + 16);
    this.controls.update();
  }

  public setRelocPickActive(active: boolean): void {
    this.relocPickActive = active;
    this.controls.enabled = !active;
    this.renderer.domElement.style.cursor = active ? "crosshair" : "grab";
    if (!active) {
      this.isDraggingReloc = false;
      this.relocGroup.visible = false;
      this.callbacks.onRelocPreview?.(null);
    }
  }

  public clearRelocOverlay(): void {
    this.isDraggingReloc = false;
    this.relocGroup.visible = false;
    this.callbacks.onRelocPreview?.(null);
  }

  public setRelocPlaneZ(zOverride: number | null): void {
    this.relocPlaneZOverride = zOverride;
  }

  public getLatestScanCopy(): {
    xyz: Float32Array;
    intensity: Float32Array | null;
    sensorId: Uint8Array | null;
    pointCount: number;
  } | null {
    if (!this.latestScanSnapshot || this.latestScanSnapshot.pointCount === 0) {
      return null;
    }
    const s = this.latestScanSnapshot;
    return {
      xyz: new Float32Array(s.xyz),
      intensity: s.intensity ? new Float32Array(s.intensity) : null,
      sensorId: s.sensorId ? new Uint8Array(s.sensorId) : null,
      pointCount: s.pointCount,
    };
  }

  public setCropBox(bounds: Box3Bounds | null): void {
    this.cropBounds = bounds;
    if (!bounds) {
      this.cropBoxGroup.visible = false;
    } else {
      const sx = Math.max(0.05, bounds.maxX - bounds.minX);
      const sy = Math.max(0.05, bounds.maxY - bounds.minY);
      const sz = Math.max(0.05, bounds.maxZ - bounds.minZ);
      this.cropBoxGroup.position.set(
        0.5 * (bounds.minX + bounds.maxX),
        0.5 * (bounds.minY + bounds.maxY),
        0.5 * (bounds.minZ + bounds.maxZ),
      );
      this.cropBoxGroup.scale.set(sx, sy, sz);
      this.cropBoxGroup.visible = true;
    }
    if (this.globalCount > 0) {
      this.recolorGlobalMap();
    }
  }

  public setOcclusionBox(bounds: Box3Bounds | null): void {
    this.occlusionBounds = bounds;
    if (!bounds) {
      this.occBoxGroup.visible = false;
    } else {
      const sx = Math.max(0.05, bounds.maxX - bounds.minX);
      const sy = Math.max(0.05, bounds.maxY - bounds.minY);
      const sz = Math.max(0.05, bounds.maxZ - bounds.minZ);
      this.occBoxGroup.position.set(
        0.5 * (bounds.minX + bounds.maxX),
        0.5 * (bounds.minY + bounds.maxY),
        0.5 * (bounds.minZ + bounds.maxZ),
      );
      this.occBoxGroup.scale.set(sx, sy, sz);
      this.occBoxGroup.visible = true;
    }
    if (this.scanCount > 0) {
      this.applyScanTransformsAndColors();
    }
  }

  public setCalibrationDelta(
    sensorId: number | null,
    delta: ExtrinsicDelta6DoF | null,
  ): void {
    this.calibSensorId = sensorId;
    this.calibDelta = delta;
    if (this.scanCount > 0) {
      this.applyScanTransformsAndColors();
    }
  }

  public getGlobalMapBounds(): Box3Bounds | null {
    if (this.globalCount === 0) return null;
    let minX = Infinity;
    let minY = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    let maxZ = -Infinity;
    const pos = this.globalPos;
    for (let i = 0; i < this.globalCount; i++) {
      const x = pos[i * 3];
      const y = pos[i * 3 + 1];
      const z = pos[i * 3 + 2];
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (z < minZ) minZ = z;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
      if (z > maxZ) maxZ = z;
    }
    return { minX, minY, minZ, maxX, maxY, maxZ };
  }

  public focusOnBounds(b: Box3Bounds): void {
    const cx = 0.5 * (b.minX + b.maxX);
    const cy = 0.5 * (b.minY + b.maxY);
    const cz = 0.5 * (b.minZ + b.maxZ);
    const span = Math.max(8, Math.hypot(b.maxX - b.minX, b.maxY - b.minY));
    this.controls.target.set(cx, cy, cz);
    this.camera.position.set(cx - span * 0.75, cy - span * 0.75, cz + span * 0.65);
    this.controls.update();
  }

  public updateTelemetry(snapshot: TelemetrySnapshot): void {
    const p = snapshot.pose;
    this.prevRobotPosition.copy(this.robotPosition);
    this.robotPosition.set(p.x, p.y, p.z);
    this.robotGroup.position.copy(this.robotPosition);
    this.robotGroup.quaternion.set(p.qx, p.qy, p.qz, p.qw);

    if (this.hasRobotPose && this.cameraMode === "follow") {
      const dx = this.robotPosition.x - this.prevRobotPosition.x;
      const dy = this.robotPosition.y - this.prevRobotPosition.y;
      const dz = this.robotPosition.z - this.prevRobotPosition.z;
      this.camera.position.x += dx;
      this.camera.position.y += dy;
      this.camera.position.z += dz;
      this.controls.target.lerp(this.robotPosition, 0.25);
    } else if (this.cameraMode === "topdown") {
      this.controls.target.copy(this.robotPosition);
      this.camera.position.set(
        this.robotPosition.x,
        this.robotPosition.y - 0.01,
        Math.max(20, this.camera.position.z),
      );
    }
    this.hasRobotPose = true;

    // Degeneracy 3D red vector arrow
    const deg = snapshot.degeneracy;
    if (this.layers.showDegeneracyVector && deg.is_degenerate) {
      const vx = deg.primary_vector[0];
      const vy = deg.primary_vector[1];
      const vz = deg.primary_vector[2];
      const norm = Math.hypot(vx, vy, vz);
      this.tmpVecA.set(norm > 1e-4 ? vx / norm : 1, norm > 1e-4 ? vy / norm : 0, norm > 1e-4 ? vz / norm : 0);
      this.degenArrow.position.set(p.x, p.y, p.z + 0.6);
      this.degenArrow.setDirection(this.tmpVecA);
      this.degenArrow.visible = true;
    } else {
      this.degenArrow.visible = false;
    }
  }

  public ingestBinaryFrame(frame: DecodedBinaryFrame): void {
    switch (frame.msgType) {
      case BinaryMsgType.CURRENT_SCAN:
        this.updateCurrentScan(frame);
        break;
      case BinaryMsgType.GLOBAL_MAP:
        this.updateGlobalMap(frame);
        break;
      case BinaryMsgType.PRIOR_MAP:
        this.updatePriorMap(frame);
        break;
      case BinaryMsgType.TRAJECTORY:
        this.updateLineBuffer(this.trajPos, this.trajGeo, frame.xyz, frame.pointCount);
        break;
      case BinaryMsgType.GT_TRAJECTORY:
        this.updateLineBuffer(this.gtPos, this.gtGeo, frame.xyz, frame.pointCount);
        break;
    }
  }

  private updatePriorMap(frame: DecodedBinaryFrame): void {
    const n = Math.min(frame.pointCount, MAX_PRIOR_MAP_POINTS);
    this.priorPos.set(frame.xyz.subarray(0, n * 3), 0);
    this.priorCount = n;
    (this.priorGeo.attributes.position as THREE.BufferAttribute).needsUpdate = true;
    this.priorGeo.setDrawRange(0, n);
  }

  private updateGlobalMap(frame: DecodedBinaryFrame): void {
    const n = Math.min(frame.pointCount, MAX_GLOBAL_MAP_POINTS);
    this.globalPos.set(frame.xyz.subarray(0, n * 3), 0);
    this.globalCount = n;
    this.globalHasInt = frame.intensity !== null;
    if (frame.intensity !== null) {
      this.globalIntCache.set(frame.intensity.subarray(0, n), 0);
    }
    this.recolorGlobalMap();
    (this.globalGeo.attributes.position as THREE.BufferAttribute).needsUpdate = true;
    this.globalGeo.setDrawRange(0, n);
  }

  private recolorGlobalMap(): void {
    const n = this.globalCount;
    const mode = this.layers.globalMapColorMode;
    const pos = this.globalPos;
    const col = this.globalCol;

    if (mode === "solid") {
      for (let i = 0; i < n; i++) {
        const o = i * 3;
        col[o] = 0.58;
        col[o + 1] = 0.64;
        col[o + 2] = 0.72;
      }
    } else if (mode === "intensity" && this.globalHasInt) {
      const inten = this.globalIntCache;
      for (let i = 0; i < n; i++) {
        const v = Math.min(1, Math.max(0.12, inten[i] / 255.0));
        const o = i * 3;
        col[o] = v * 0.85;
        col[o + 1] = v * 0.95;
        col[o + 2] = v;
      }
    } else {
      // Elevation Turbo/Jet rainbow
      let zMin = Infinity;
      let zMax = -Infinity;
      for (let i = 0; i < n; i++) {
        const z = pos[i * 3 + 2];
        if (z < zMin) zMin = z;
        if (z > zMax) zMax = z;
      }
      const span = Math.max(0.5, zMax - zMin);
      for (let i = 0; i < n; i++) {
        const t = (pos[i * 3 + 2] - zMin) / span;
        writeTurboColor(t, col, i * 3);
      }
    }
    if (this.cropBounds) {
      const b = this.cropBounds;
      for (let i = 0; i < n; i++) {
        const o = i * 3;
        const x = pos[o];
        const y = pos[o + 1];
        const z = pos[o + 2];
        const inside =
          x >= b.minX &&
          x <= b.maxX &&
          y >= b.minY &&
          y <= b.maxY &&
          z >= b.minZ &&
          z <= b.maxZ;
        if (!inside) {
          col[o] = 0.25;
          col[o + 1] = 0.14;
          col[o + 2] = 0.16;
        }
      }
    }
    (this.globalGeo.attributes.color as THREE.BufferAttribute).needsUpdate = true;
  }

  private updateCurrentScan(frame: DecodedBinaryFrame): void {
    const n = Math.min(frame.pointCount, MAX_CURRENT_SCAN_POINTS);
    this.scanRawPos.set(frame.xyz.subarray(0, n * 3), 0);
    this.scanCount = n;
    this.scanHasSid = frame.sensorId !== null;
    if (frame.sensorId !== null) {
      this.scanSidCache.set(frame.sensorId.subarray(0, n), 0);
    }
    this.latestScanSnapshot = {
      xyz: new Float32Array(frame.xyz.subarray(0, n * 3)),
      intensity: frame.intensity ? new Float32Array(frame.intensity.subarray(0, n)) : null,
      sensorId: frame.sensorId ? new Uint8Array(frame.sensorId.subarray(0, n)) : null,
      pointCount: n,
    };
    this.applyScanTransformsAndColors();
    this.scanGeo.setDrawRange(0, n);
  }

  private applyScanTransformsAndColors(): void {
    const n = this.scanCount;
    const raw = this.scanRawPos;
    const out = this.scanPos;
    const col = this.scanCol;
    const sids = this.scanSidCache;

    const hasCalib =
      this.calibSensorId !== null && this.calibDelta !== null && this.scanHasSid;
    let r00 = 1, r01 = 0, r02 = 0, r10 = 0, r11 = 1, r12 = 0, r20 = 0, r21 = 0, r22 = 1;
    let dx = 0, dy = 0, dz = 0;
    if (hasCalib && this.calibDelta) {
      const m = quatToRotMat3(
        deltaEulerDegToQuat(
          this.calibDelta.drollDeg,
          this.calibDelta.dpitchDeg,
          this.calibDelta.dyawDeg,
        ),
      );
      r00 = m[0]; r01 = m[1]; r02 = m[2];
      r10 = m[3]; r11 = m[4]; r12 = m[5];
      r20 = m[6]; r21 = m[7]; r22 = m[8];
      dx = this.calibDelta.dx;
      dy = this.calibDelta.dy;
      dz = this.calibDelta.dz;
    }

    const useSensorId =
      this.layers.currentScanColorMode === "sensor_id" && this.scanHasSid;
    const paletteLen = SENSOR_PALETTE_RGB.length;
    const occ = this.occlusionBounds;

    for (let i = 0; i < n; i++) {
      const o = i * 3;
      let px = raw[o];
      let py = raw[o + 1];
      let pz = raw[o + 2];

      if (hasCalib && sids[i] === this.calibSensorId) {
        const tx = r00 * px + r01 * py + r02 * pz + dx;
        const ty = r10 * px + r11 * py + r12 * pz + dy;
        const tz = r20 * px + r21 * py + r22 * pz + dz;
        px = tx;
        py = ty;
        pz = tz;
      }

      out[o] = px;
      out[o + 1] = py;
      out[o + 2] = pz;

      if (
        occ &&
        px >= occ.minX &&
        px <= occ.maxX &&
        py >= occ.minY &&
        py <= occ.maxY &&
        pz >= occ.minZ &&
        pz <= occ.maxZ
      ) {
        // Highlight points inside self_occlusion_box in vivid red (#EF4444)
        col[o] = 0.937;
        col[o + 1] = 0.267;
        col[o + 2] = 0.267;
      } else if (useSensorId) {
        const rgb = SENSOR_PALETTE_RGB[sids[i] % paletteLen];
        col[o] = rgb[0];
        col[o + 1] = rgb[1];
        col[o + 2] = rgb[2];
      } else {
        col[o] = 0.176;
        col[o + 1] = 0.831;
        col[o + 2] = 0.749;
      }
    }

    (this.scanGeo.attributes.position as THREE.BufferAttribute).needsUpdate = true;
    (this.scanGeo.attributes.color as THREE.BufferAttribute).needsUpdate = true;
  }

  private recolorCurrentScan(): void {
    this.applyScanTransformsAndColors();
  }

  private updateLineBuffer(
    target: Float32Array,
    geo: THREE.BufferGeometry,
    src: Float32Array,
    count: number,
  ): void {
    const n = Math.min(count, MAX_TRAJECTORY_POINTS);
    target.set(src.subarray(0, n * 3), 0);
    (geo.attributes.position as THREE.BufferAttribute).needsUpdate = true;
    geo.setDrawRange(0, n);
  }

  private raycastGround(ev: PointerEvent, out: THREE.Vector3): boolean {
    const rect = this.renderer.domElement.getBoundingClientRect();
    this.tmpNdc.x = ((ev.clientX - rect.left) / rect.width) * 2 - 1;
    this.tmpNdc.y = -((ev.clientY - rect.top) / rect.height) * 2 + 1;
    const planeZ =
      this.relocPlaneZOverride !== null
        ? this.relocPlaneZOverride
        : this.hasRobotPose
          ? this.robotPosition.z
          : 0;
    this.groundPlane.constant = -planeZ;
    this.raycaster.setFromCamera(this.tmpNdc, this.camera);
    return this.raycaster.ray.intersectPlane(this.groundPlane, out) !== null;
  }

  private readonly onPointerDown = (ev: PointerEvent): void => {
    if (!this.relocPickActive || ev.button !== 0) return;
    if (!this.raycastGround(ev, this.relocAnchor)) return;
    this.isDraggingReloc = true;
    this.relocYawRad = 0;
    this.relocGroup.position.copy(this.relocAnchor);
    this.relocArrow.setDirection(new THREE.Vector3(1, 0, 0));
    this.relocArrow.setLength(2.5, 0.65, 0.38);
    this.relocGroup.visible = true;
    this.callbacks.onRelocPreview?.({
      x: this.relocAnchor.x,
      y: this.relocAnchor.y,
      yawDeg: 0,
    });
  };

  private readonly onPointerMove = (ev: PointerEvent): void => {
    if (!this.relocPickActive || !this.isDraggingReloc) return;
    if (!this.raycastGround(ev, this.tmpVecB)) return;
    const dx = this.tmpVecB.x - this.relocAnchor.x;
    const dy = this.tmpVecB.y - this.relocAnchor.y;
    const dist = Math.hypot(dx, dy);
    if (dist > 0.05) {
      this.relocYawRad = Math.atan2(dy, dx);
      this.tmpVecA.set(dx / dist, dy / dist, 0);
      this.relocArrow.setDirection(this.tmpVecA);
      const arrowLen = Math.min(8.0, Math.max(1.8, dist));
      this.relocArrow.setLength(arrowLen, 0.65, 0.38);
    }
    this.callbacks.onRelocPreview?.({
      x: this.relocAnchor.x,
      y: this.relocAnchor.y,
      yawDeg: this.relocYawRad * RAD2DEG,
    });
  };

  private readonly onPointerUp = (ev: PointerEvent): void => {
    if (!this.relocPickActive || !this.isDraggingReloc) return;
    this.isDraggingReloc = false;
    const rect = this.renderer.domElement.getBoundingClientRect();
    this.callbacks.onRelocConfirmReady?.({
      x: this.relocAnchor.x,
      y: this.relocAnchor.y,
      z: this.relocAnchor.z,
      yawRad: this.relocYawRad,
      screenX: ev.clientX - rect.left,
      screenY: ev.clientY - rect.top,
    });
  };

  private readonly onContextLost = (ev: Event): void => {
    ev.preventDefault();
    this.contextLostCount += 1;
  };

  public getDebugStats(): WebGLDebugStats {
    const renderedPoints =
      (this.layers.showCurrentScan ? this.scanCount : 0) +
      (this.layers.showGlobalMap ? this.globalCount : 0) +
      (this.layers.showPriorMap ? this.priorCount : 0);
    return {
      fps: this.lastFps,
      renderedPoints,
      scanPoints: this.scanCount,
      globalMapPoints: this.globalCount,
      priorMapPoints: this.priorCount,
      geometries: this.renderer.info.memory.geometries,
      textures: this.renderer.info.memory.textures,
      contextLostCount: this.contextLostCount,
    };
  }

  private handleResize(): void {
    if (this.disposed) return;
    const width = Math.max(1, this.container.clientWidth);
    const height = Math.max(1, this.container.clientHeight);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height);
  }

  private startLoop(): void {
    const tick = () => {
      if (this.disposed) return;
      this.rafId = window.requestAnimationFrame(tick);
      this.controls.update();
      this.renderer.render(this.scene, this.camera);

      this.frameCounter++;
      const now = performance.now();
      const dt = now - this.lastStatsTime;
      if (dt >= 500) {
        const fps = (this.frameCounter * 1000) / dt;
        this.lastFps = fps;
        this.frameCounter = 0;
        this.lastStatsTime = now;
        const renderedPoints =
          (this.layers.showCurrentScan ? this.scanCount : 0) +
          (this.layers.showGlobalMap ? this.globalCount : 0) +
          (this.layers.showPriorMap ? this.priorCount : 0);
        this.callbacks.onStats?.({
          fps,
          renderedPoints,
          scanPoints: this.scanCount,
          globalMapPoints: this.globalCount,
          priorMapPoints: this.priorCount,
        });
      }
    };
    tick();
  }

  public dispose(): void {
    this.disposed = true;
    if (this.rafId !== null) {
      window.cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
    this.resizeObserver.disconnect();
    const dom = this.renderer.domElement;
    dom.removeEventListener("pointerdown", this.onPointerDown);
    dom.removeEventListener("pointermove", this.onPointerMove);
    dom.removeEventListener("pointerup", this.onPointerUp);
    dom.removeEventListener("webglcontextlost", this.onContextLost);

    this.controls.dispose();
    this.scene.traverse((obj) => {
      if (obj instanceof THREE.Mesh || obj instanceof THREE.Line || obj instanceof THREE.Points) {
        obj.geometry?.dispose();
        if (Array.isArray(obj.material)) {
          obj.material.forEach((m) => m.dispose());
        } else {
          obj.material?.dispose();
        }
      }
    });
    this.renderer.dispose();
    this.renderer.forceContextLoss();
    if (dom.parentElement === this.container) {
      this.container.removeChild(dom);
    }
  }
}
