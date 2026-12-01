/**
 * app.js
 * Controller, Animation Loop, User Interaction, and Benchmark Suite for RRT Simulation
 */

document.addEventListener('DOMContentLoaded', () => {
  // --- DOM Elements ---
  const canvas = document.getElementById('simCanvas');
  const ctx = canvas.getContext('2d');

  const startBtn = document.getElementById('startBtn');
  const pauseBtn = document.getElementById('pauseBtn');
  const resetBtn = document.getElementById('resetBtn');
  const regenMapBtn = document.getElementById('regenMapBtn');
  const resetPointsBtn = document.getElementById('resetPointsBtn');

  const mapSelect = document.getElementById('mapSelect');
  const mapBadge = document.getElementById('mapBadge');
  const statusPill = document.getElementById('statusPill');

  const stepSizeInput = document.getElementById('stepSizeInput');
  const stepSizeVal = document.getElementById('stepSizeVal');
  const goalBiasInput = document.getElementById('goalBiasInput');
  const goalBiasVal = document.getElementById('goalBiasVal');
  const maxIterInput = document.getElementById('maxIterInput');
  const maxIterVal = document.getElementById('maxIterVal');
  const animSpeedInput = document.getElementById('animSpeedInput');
  const animSpeedVal = document.getElementById('animSpeedVal');

  const smoothPathCheck = document.getElementById('smoothPathCheck');
  const showTreeCheck = document.getElementById('showTreeCheck');

  // Stats Elements
  const statComputeTime = document.getElementById('statComputeTime');
  const statNodes = document.getElementById('statNodes');
  const statPathLen = document.getElementById('statPathLen');
  const statEfficiency = document.getElementById('statEfficiency');
  const statRobotStatus = document.getElementById('statRobotStatus');
  const statProgress = document.getElementById('statProgress');
  const canvasStatusText = document.getElementById('canvasStatusText');
  const robotCoordsText = document.getElementById('robotCoordsText');

  // Modal Benchmark Elements
  const openBenchmarkBtn = document.getElementById('openBenchmarkBtn');
  const closeBenchmarkModal = document.getElementById('closeBenchmarkModal');
  const benchmarkModal = document.getElementById('benchmarkModal');
  const startBenchmarkBtn = document.getElementById('startBenchmarkBtn');
  const exportCsvBtn = document.getElementById('exportCsvBtn');
  const benchmarkRunsSelect = document.getElementById('benchmarkRunsSelect');
  const benchmarkProgressWrapper = document.getElementById('benchmarkProgressWrapper');
  const benchmarkProgressStatus = document.getElementById('benchmarkProgressStatus');
  const benchmarkProgressPercent = document.getElementById('benchmarkProgressPercent');
  const benchmarkProgressBar = document.getElementById('benchmarkProgressBar');
  const benchmarkTableBody = document.getElementById('benchmarkTableBody');
  const summaryCardsGrid = document.getElementById('summaryCardsGrid');
  const overallAvgTime = document.getElementById('overallAvgTime');
  const overallSuccessRate = document.getElementById('overallSuccessRate');
  const overallAvgNodes = document.getElementById('overallAvgNodes');
  const overallAvgEfficiency = document.getElementById('overallAvgEfficiency');

  // --- High-DPI Canvas Scaling ---
  const logicalWidth = 960;
  const logicalHeight = 640;
  const dpr = window.devicePixelRatio || 1;
  canvas.width = logicalWidth * dpr;
  canvas.height = logicalHeight * dpr;
  ctx.scale(dpr, dpr);

  // --- State Variables ---
  let currentMapIndex = 0; // 0 to 4 correspond to Maps 1 to 5
  let currentMap = BENCHMARK_MAPS[0];
  let customMapSeed = Date.now();

  const planner = new RRTPlanner({
    width: logicalWidth,
    height: logicalHeight,
    stepSize: parseInt(stepSizeInput.value),
    goalBias: parseInt(goalBiasInput.value) / 100,
    maxIterations: parseInt(maxIterInput.value),
    robotRadius: 6,
    start: currentMap.start,
    goal: currentMap.goal,
    obstacles: currentMap.obstacles
  });

  // Simulation Status: 'IDLE' | 'SEARCHING' | 'PAUSED' | 'NAVIGATING' | 'SUCCESS' | 'FAILED'
  let simState = 'IDLE';
  let animFrameId = null;

  // Robot Navigation Animation
  const robot = {
    x: currentMap.start.x,
    y: currentMap.start.y,
    radius: 7,
    speed: 3.5, // px per frame
    path: [],
    pathIndex: 0,
    segmentProgress: 0,
    trail: [],
    heading: 0
  };

  // Drag and Drop
  let draggingTarget = null; // 'start' | 'goal' | null

  // Benchmark results storage
  let lastBenchmarkData = null;

  // --- Helper Functions ---

  function updateStatus(state, message) {
    simState = state;
    statusPill.className = 'status-pill';

    switch (state) {
      case 'IDLE':
        statusPill.textContent = 'Ready';
        statusPill.classList.add('status-ready');
        startBtn.disabled = false;
        pauseBtn.disabled = true;
        pauseBtn.textContent = 'Pause';
        statRobotStatus.textContent = 'Idle';
        if (message) canvasStatusText.innerHTML = message;
        break;
      case 'SEARCHING':
        statusPill.textContent = 'Exploring';
        statusPill.classList.add('status-running');
        startBtn.disabled = true;
        pauseBtn.disabled = false;
        pauseBtn.textContent = 'Pause';
        statRobotStatus.textContent = 'RRT Exploring...';
        canvasStatusText.innerHTML = '⚡ Rapidly-exploring Random Tree is sampling $C_{free}$...';
        break;
      case 'PAUSED':
        statusPill.textContent = 'Paused';
        statusPill.classList.add('status-running');
        pauseBtn.textContent = 'Resume';
        statRobotStatus.textContent = 'Paused';
        canvasStatusText.innerHTML = '⏸ Simulation paused. Click Resume to continue.';
        break;
      case 'NAVIGATING':
        statusPill.textContent = 'Navigating';
        statusPill.classList.add('status-running');
        startBtn.disabled = true;
        pauseBtn.disabled = false;
        statRobotStatus.textContent = 'Traversing Path';
        canvasStatusText.innerHTML = '🚀 Path discovered! Point robot is moving along collision-free trajectory.';
        break;
      case 'SUCCESS':
        statusPill.textContent = 'Goal Reached';
        statusPill.classList.add('status-success');
        startBtn.disabled = false;
        pauseBtn.disabled = true;
        statRobotStatus.textContent = 'Goal Reached!';
        statProgress.textContent = '100%';
        canvasStatusText.innerHTML = '🎉 <strong>Success!</strong> Robot successfully navigated to the goal.';
        break;
      case 'FAILED':
        statusPill.textContent = 'Max Iterations';
        statusPill.classList.add('status-failed');
        startBtn.disabled = false;
        pauseBtn.disabled = true;
        statRobotStatus.textContent = 'Path Not Found';
        canvasStatusText.innerHTML = '⚠️ <strong>Search Failed:</strong> Max iterations reached before discovering path. Try increasing step size or iterations.';
        break;
    }
  }

  function loadSelectedMap() {
    const val = mapSelect.value;
    if (val === 'custom') {
      currentMap = generateProceduralMap(customMapSeed, { x: 80, y: 80 }, { x: 880, y: 560 });
      mapBadge.textContent = 'Procedural';
    } else {
      currentMapIndex = parseInt(val) - 1;
      currentMap = BENCHMARK_MAPS[currentMapIndex];
      mapBadge.textContent = `Map ${val}/5`;
    }

    planner.setMap(currentMap);
    resetSimulationState();
  }

  function resetSimulationState() {
    if (animFrameId) cancelAnimationFrame(animFrameId);
    planner.init();

    robot.x = planner.start.x;
    robot.y = planner.start.y;
    robot.path = [];
    robot.pathIndex = 0;
    robot.segmentProgress = 0;
    robot.trail = [];
    robot.heading = 0;

    statComputeTime.textContent = '0.0 ms';
    statNodes.textContent = '1';
    statPathLen.textContent = '0 px';
    statEfficiency.textContent = '0.0%';
    statProgress.textContent = '0%';
    robotCoordsText.textContent = `Robot (x, y): [${Math.round(robot.x)}, ${Math.round(robot.y)}]`;

    updateStatus('IDLE', 'Click <strong>Start Simulation</strong> to plan and navigate. Drag Start/Goal to relocate.');
    render();
  }

  // --- Rendering Pipeline ---

  function render() {
    ctx.clearRect(0, 0, logicalWidth, logicalHeight);

    // 1. Grid Background
    drawGrid();

    // 2. Obstacles
    drawObstacles();

    // 3. RRT Exploration Tree
    if (showTreeCheck.checked) {
      drawTree();
    }

    // 4. Paths (Raw & Smoothed)
    drawPaths();

    // 5. Start and Goal Locations
    drawStartGoal();

    // 6. Point Robot with Trail
    drawRobot();
  }

  function drawGrid() {
    ctx.strokeStyle = '#111827';
    ctx.lineWidth = 1;
    const gridSize = 40;

    ctx.beginPath();
    for (let x = 0; x <= logicalWidth; x += gridSize) {
      ctx.moveTo(x, 0);
      ctx.lineTo(x, logicalHeight);
    }
    for (let y = 0; y <= logicalHeight; y += gridSize) {
      ctx.moveTo(0, y);
      ctx.lineTo(logicalWidth, y);
    }
    ctx.stroke();

    // Canvas border highlight
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 2;
    ctx.strokeRect(1, 1, logicalWidth - 2, logicalHeight - 2);
  }

  function drawObstacles() {
    for (let i = 0; i < planner.obstacles.length; i++) {
      const obs = planner.obstacles[i];

      ctx.save();
      if (obs.type === 'circle') {
        // Gradient fill
        const grad = ctx.createRadialGradient(obs.x - obs.r * 0.3, obs.y - obs.r * 0.3, obs.r * 0.1, obs.x, obs.y, obs.r);
        grad.addColorStop(0, '#475569');
        grad.addColorStop(1, '#1e293b');

        ctx.fillStyle = grad;
        ctx.strokeStyle = '#64748b';
        ctx.lineWidth = 2;

        ctx.beginPath();
        ctx.arc(obs.x, obs.y, obs.r, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      } else if (obs.type === 'rect') {
        const grad = ctx.createLinearGradient(obs.x, obs.y, obs.x + obs.w, obs.y + obs.h);
        grad.addColorStop(0, '#334155');
        grad.addColorStop(1, '#1e293b');

        ctx.fillStyle = grad;
        ctx.strokeStyle = '#64748b';
        ctx.lineWidth = 2;

        ctx.beginPath();
        // Slightly rounded rectangles for research aesthetic
        const r = 4;
        ctx.roundRect ? ctx.roundRect(obs.x, obs.y, obs.w, obs.h, r) : ctx.rect(obs.x, obs.y, obs.w, obs.h);
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();
    }
  }

  function drawTree() {
    if (planner.nodes.length <= 1) return;

    ctx.save();
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.32)'; // cyan branch lines
    ctx.lineWidth = 1.2;

    ctx.beginPath();
    for (let i = 1; i < planner.nodes.length; i++) {
      const node = planner.nodes[i];
      if (node.parent) {
        ctx.moveTo(node.parent.x, node.parent.y);
        ctx.lineTo(node.x, node.y);
      }
    }
    ctx.stroke();

    // Draw recent nodes as subtle dots
    ctx.fillStyle = 'rgba(56, 189, 248, 0.6)';
    for (let i = Math.max(1, planner.nodes.length - 200); i < planner.nodes.length; i++) {
      const node = planner.nodes[i];
      ctx.beginPath();
      ctx.arc(node.x, node.y, 1.5, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  function drawPaths() {
    // 1. Raw jagged path
    if (planner.rawPath && planner.rawPath.length > 1) {
      ctx.save();
      ctx.strokeStyle = 'rgba(245, 158, 11, 0.45)'; // Amber
      ctx.lineWidth = 2;
      ctx.setLineDash([5, 4]);

      ctx.beginPath();
      ctx.moveTo(planner.rawPath[0].x, planner.rawPath[0].y);
      for (let i = 1; i < planner.rawPath.length; i++) {
        ctx.lineTo(planner.rawPath[i].x, planner.rawPath[i].y);
      }
      ctx.stroke();
      ctx.restore();
    }

    // 2. Active Chosen Path (Smoothed if checked, else raw)
    const activePath = smoothPathCheck.checked && planner.smoothedPath.length > 0
      ? planner.smoothedPath
      : planner.rawPath;

    if (activePath && activePath.length > 1) {
      ctx.save();
      // Outer glow
      ctx.strokeStyle = 'rgba(34, 211, 238, 0.4)';
      ctx.lineWidth = 6;
      ctx.beginPath();
      ctx.moveTo(activePath[0].x, activePath[0].y);
      for (let i = 1; i < activePath.length; i++) {
        ctx.lineTo(activePath[i].x, activePath[i].y);
      }
      ctx.stroke();

      // Core Path Line
      ctx.strokeStyle = '#22d3ee'; // Neon Cyan
      ctx.lineWidth = 3;
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(activePath[0].x, activePath[0].y);
      for (let i = 1; i < activePath.length; i++) {
        ctx.lineTo(activePath[i].x, activePath[i].y);
      }
      ctx.stroke();

      // Waypoint nodes
      ctx.fillStyle = '#f8fafc';
      for (let i = 0; i < activePath.length; i++) {
        ctx.beginPath();
        ctx.arc(activePath[i].x, activePath[i].y, 3, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.restore();
    }
  }

  function drawStartGoal() {
    const time = Date.now() * 0.003;

    // Start Position (Green)
    ctx.save();
    const pulseStart = Math.sin(time) * 3;
    ctx.fillStyle = 'rgba(34, 197, 94, 0.2)';
    ctx.beginPath();
    ctx.arc(planner.start.x, planner.start.y, 18 + pulseStart, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = '#22c55e';
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(planner.start.x, planner.start.y, 9, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = '#fff';
    ctx.font = 'bold 10px var(--font-sans)';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('S', planner.start.x, planner.start.y);
    ctx.restore();

    // Goal Position (Red Target)
    ctx.save();
    const pulseGoal = Math.cos(time) * 4;
    ctx.fillStyle = 'rgba(239, 68, 68, 0.15)';
    ctx.beginPath();
    ctx.arc(planner.goal.x, planner.goal.y, planner.goalTolerance + pulseGoal, 0, Math.PI * 2);
    ctx.fill();

    // Concentric Target Rings
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(planner.goal.x, planner.goal.y, 14, 0, Math.PI * 2);
    ctx.stroke();

    ctx.fillStyle = '#ef4444';
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(planner.goal.x, planner.goal.y, 8, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = '#fff';
    ctx.font = 'bold 10px var(--font-sans)';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('G', planner.goal.x, planner.goal.y);
    ctx.restore();
  }

  function drawRobot() {
    // Draw past trajectory trail
    if (robot.trail.length > 1) {
      ctx.save();
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.6)';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(robot.trail[0].x, robot.trail[0].y);
      for (let i = 1; i < robot.trail.length; i++) {
        ctx.lineTo(robot.trail[i].x, robot.trail[i].y);
      }
      ctx.stroke();
      ctx.restore();
    }

    // Draw Point Robot Body
    ctx.save();
    // Halo glow
    ctx.fillStyle = 'rgba(56, 189, 248, 0.35)';
    ctx.beginPath();
    ctx.arc(robot.x, robot.y, robot.radius + 6, 0, Math.PI * 2);
    ctx.fill();

    // Core body
    ctx.fillStyle = '#38bdf8';
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(robot.x, robot.y, robot.radius, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    // Heading indicator arrow/nose
    const noseLength = robot.radius + 5;
    const nx = robot.x + Math.cos(robot.heading) * noseLength;
    const ny = robot.y + Math.sin(robot.heading) * noseLength;

    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(robot.x, robot.y);
    ctx.lineTo(nx, ny);
    ctx.stroke();
    ctx.restore();
  }

  // --- Animation & Execution Loop ---

  function runSimulationLoop() {
    if (simState === 'PAUSED') return;

    if (simState === 'SEARCHING') {
      const speedLevel = parseInt(animSpeedInput.value);
      // Determine steps per frame based on speed setting (1 to 5)
      const stepsPerFrame = speedLevel === 1 ? 1 : speedLevel === 2 ? 4 : speedLevel === 3 ? 12 : speedLevel === 4 ? 30 : 70;

      let result = null;
      for (let i = 0; i < stepsPerFrame; i++) {
        result = planner.step();
        if (result.status === 'reached' || result.status === 'failed') break;
      }

      // Update live telemetry
      const elapsed = performance.now() - planner.startTime;
      statComputeTime.textContent = `${elapsed.toFixed(1)} ms`;
      statNodes.textContent = planner.nodes.length;

      if (result && result.status === 'reached') {
        const path = smoothPathCheck.checked ? planner.smoothedPath : planner.rawPath;
        const pLen = planner.computePathLength(path);
        const eff = planner.getEfficiency(path);

        statPathLen.textContent = `${pLen.toFixed(1)} px`;
        statEfficiency.textContent = `${(eff * 100).toFixed(1)}%`;
        statComputeTime.textContent = `${(planner.endTime - planner.startTime).toFixed(1)} ms`;

        // Prepare robot to traverse the found path!
        robot.path = [...path];
        robot.pathIndex = 0;
        robot.segmentProgress = 0;
        robot.trail = [{ x: robot.x, y: robot.y }];

        updateStatus('NAVIGATING');
      } else if (result && result.status === 'failed') {
        updateStatus('FAILED');
      }
    } else if (simState === 'NAVIGATING') {
      advanceRobotAlongPath();
    }

    render();

    if (simState === 'SEARCHING' || simState === 'NAVIGATING' || draggingTarget) {
      animFrameId = requestAnimationFrame(runSimulationLoop);
    }
  }

  function advanceRobotAlongPath() {
    if (!robot.path || robot.path.length < 2 || robot.pathIndex >= robot.path.length - 1) {
      updateStatus('SUCCESS');
      return;
    }

    const speedLevel = parseInt(animSpeedInput.value);
    const speed = speedLevel === 1 ? 1.5 : speedLevel === 2 ? 2.5 : speedLevel === 3 ? 4.0 : speedLevel === 4 ? 6.0 : 9.0;

    const p1 = robot.path[robot.pathIndex];
    const p2 = robot.path[robot.pathIndex + 1];
    const segDist = Math.hypot(p2.x - p1.x, p2.y - p1.y);

    if (segDist === 0) {
      robot.pathIndex++;
      return;
    }

    // Set heading towards next waypoint
    robot.heading = Math.atan2(p2.y - p1.y, p2.x - p1.x);

    robot.segmentProgress += speed;

    if (robot.segmentProgress >= segDist) {
      // Reached waypoint
      robot.x = p2.x;
      robot.y = p2.y;
      robot.trail.push({ x: p2.x, y: p2.y });
      robot.pathIndex++;
      robot.segmentProgress = 0;

      if (robot.pathIndex >= robot.path.length - 1) {
        updateStatus('SUCCESS');
      }
    } else {
      const t = robot.segmentProgress / segDist;
      robot.x = p1.x + t * (p2.x - p1.x);
      robot.y = p1.y + t * (p2.y - p1.y);
      robot.trail.push({ x: robot.x, y: robot.y });
    }

    // Update coordinates & progress
    robotCoordsText.textContent = `Robot (x, y): [${Math.round(robot.x)}, ${Math.round(robot.y)}]`;
    const totalWaypoints = robot.path.length - 1;
    const progress = Math.min(100, Math.round(((robot.pathIndex + (segDist > 0 ? robot.segmentProgress / segDist : 0)) / totalWaypoints) * 100));
    statProgress.textContent = `${progress}%`;
  }

  // --- UI Event Handlers ---

  startBtn.addEventListener('click', () => {
    if (simState === 'IDLE' || simState === 'SUCCESS' || simState === 'FAILED') {
      planner.stepSize = parseInt(stepSizeInput.value);
      planner.goalBias = parseInt(goalBiasInput.value) / 100;
      planner.maxIterations = parseInt(maxIterInput.value);

      planner.init();
      robot.x = planner.start.x;
      robot.y = planner.start.y;
      robot.trail = [];
      robot.path = [];
      robot.pathIndex = 0;
      robot.segmentProgress = 0;

      updateStatus('SEARCHING');
      animFrameId = requestAnimationFrame(runSimulationLoop);
    }
  });

  pauseBtn.addEventListener('click', () => {
    if (simState === 'SEARCHING' || simState === 'NAVIGATING') {
      updateStatus('PAUSED');
      if (animFrameId) cancelAnimationFrame(animFrameId);
    } else if (simState === 'PAUSED') {
      updateStatus(robot.path.length > 0 && robot.pathIndex < robot.path.length - 1 ? 'NAVIGATING' : 'SEARCHING');
      animFrameId = requestAnimationFrame(runSimulationLoop);
    }
  });

  resetBtn.addEventListener('click', () => {
    resetSimulationState();
  });

  mapSelect.addEventListener('change', () => {
    loadSelectedMap();
  });

  regenMapBtn.addEventListener('click', () => {
    if (mapSelect.value === 'custom') {
      customMapSeed = Math.floor(Math.random() * 1000000);
      loadSelectedMap();
    } else {
      // Re-initialize current map
      loadSelectedMap();
    }
  });

  resetPointsBtn.addEventListener('click', () => {
    if (mapSelect.value === 'custom') {
      planner.setStart({ x: 80, y: 80 });
      planner.setGoal({ x: 880, y: 560 });
    } else {
      const def = BENCHMARK_MAPS[currentMapIndex];
      planner.setStart(def.start);
      planner.setGoal(def.goal);
    }
    resetSimulationState();
  });

  // Slider inputs
  stepSizeInput.addEventListener('input', (e) => {
    stepSizeVal.textContent = `${e.target.value} px`;
    planner.stepSize = parseInt(e.target.value);
  });

  goalBiasInput.addEventListener('input', (e) => {
    goalBiasVal.textContent = `${e.target.value} %`;
    planner.goalBias = parseInt(e.target.value) / 100;
  });

  maxIterInput.addEventListener('input', (e) => {
    maxIterVal.textContent = e.target.value;
    planner.maxIterations = parseInt(e.target.value);
  });

  animSpeedInput.addEventListener('input', (e) => {
    const val = parseInt(e.target.value);
    const labels = ['Slow', 'Medium', 'Fast', 'Super Fast', 'Instantaneous'];
    animSpeedVal.textContent = labels[val - 1];
  });

  smoothPathCheck.addEventListener('change', () => {
    render();
  });

  showTreeCheck.addEventListener('change', () => {
    render();
  });

  // --- Canvas Mouse Drag & Drop for Start & Goal ---

  function getCanvasCoords(e) {
    const rect = canvas.getBoundingClientRect();
    const scaleX = logicalWidth / rect.width;
    const scaleY = logicalHeight / rect.height;
    return {
      x: (e.clientX - rect.x) * scaleX,
      y: (e.clientY - rect.y) * scaleY
    };
  }

  canvas.addEventListener('mousedown', (e) => {
    if (simState === 'SEARCHING' || simState === 'NAVIGATING') return;

    const coords = getCanvasCoords(e);
    const distStart = Math.hypot(coords.x - planner.start.x, coords.y - planner.start.y);
    const distGoal = Math.hypot(coords.x - planner.goal.x, coords.y - planner.goal.y);

    if (distStart <= 22) {
      draggingTarget = 'start';
    } else if (distGoal <= 22) {
      draggingTarget = 'goal';
    }
  });

  canvas.addEventListener('mousemove', (e) => {
    const coords = getCanvasCoords(e);

    if (draggingTarget) {
      // Check collision
      if (!planner.isPointInCollision(coords, 10)) {
        if (draggingTarget === 'start') {
          planner.setStart(coords);
          robot.x = coords.x;
          robot.y = coords.y;
          robotCoordsText.textContent = `Robot (x, y): [${Math.round(robot.x)}, ${Math.round(robot.y)}]`;
        } else if (draggingTarget === 'goal') {
          planner.setGoal(coords);
        }
      }
      render();
    } else {
      // Hover cursor feedback
      const distStart = Math.hypot(coords.x - planner.start.x, coords.y - planner.start.y);
      const distGoal = Math.hypot(coords.x - planner.goal.x, coords.y - planner.goal.y);
      if (distStart <= 22 || distGoal <= 22) {
        canvas.style.cursor = 'grab';
      } else {
        canvas.style.cursor = 'crosshair';
      }
    }
  });

  window.addEventListener('mouseup', () => {
    if (draggingTarget) {
      draggingTarget = null;
      canvas.style.cursor = 'crosshair';
      resetSimulationState();
    }
  });

  // --- Benchmark Suite Runner ---

  openBenchmarkBtn.addEventListener('click', () => {
    benchmarkModal.classList.add('active');
  });

  closeBenchmarkModal.addEventListener('click', () => {
    benchmarkModal.classList.remove('active');
  });

  benchmarkModal.addEventListener('click', (e) => {
    if (e.target === benchmarkModal) benchmarkModal.classList.remove('active');
  });

  startBenchmarkBtn.addEventListener('click', async () => {
    startBenchmarkBtn.disabled = true;
    exportCsvBtn.disabled = true;
    benchmarkProgressWrapper.style.display = 'block';
    summaryCardsGrid.style.display = 'none';

    const runsPerMap = parseInt(benchmarkRunsSelect.value);
    const benchmarkResults = [];

    const testStepSize = parseInt(stepSizeInput.value);
    const testGoalBias = parseInt(goalBiasInput.value) / 100;
    const testMaxIter = parseInt(maxIterInput.value);

    // Iterate over all 5 benchmark maps
    for (let mapIdx = 0; mapIdx < BENCHMARK_MAPS.length; mapIdx++) {
      const mapItem = BENCHMARK_MAPS[mapIdx];
      benchmarkProgressStatus.textContent = `Evaluating Map ${mapIdx + 1}/5: ${mapItem.name} (${runsPerMap} trials)...`;

      const mapTimes = [];
      const mapNodes = [];
      const mapPathLengths = [];
      const mapEfficiencies = [];
      let successCount = 0;

      for (let run = 0; run < runsPerMap; run++) {
        // Update progress UI
        const currentTotalTrial = mapIdx * runsPerMap + run;
        const totalTrials = BENCHMARK_MAPS.length * runsPerMap;
        const pct = Math.round((currentTotalTrial / totalTrials) * 100);
        benchmarkProgressBar.style.width = `${pct}%`;
        benchmarkProgressPercent.textContent = `${pct}%`;

        // Allow UI to breathe
        await new Promise(r => setTimeout(r, 8));

        // Create isolated test planner instance
        const testPlanner = new RRTPlanner({
          width: logicalWidth,
          height: logicalHeight,
          stepSize: testStepSize,
          goalBias: testGoalBias,
          maxIterations: testMaxIter,
          start: mapItem.start,
          goal: mapItem.goal,
          obstacles: mapItem.obstacles
        });

        const res = testPlanner.solveSync();

        if (res.success) {
          successCount++;
          mapTimes.push(res.timeMs);
          mapNodes.push(res.nodesCount);
          const pLen = res.smoothedPathLength || res.rawPathLength;
          mapPathLengths.push(pLen);
          mapEfficiencies.push(testPlanner.getEfficiency(res.smoothedPath || res.rawPath));
        } else {
          mapTimes.push(res.timeMs);
          mapNodes.push(res.nodesCount);
        }
      }

      const avgTime = mapTimes.length ? (mapTimes.reduce((a, b) => a + b, 0) / mapTimes.length) : 0;
      const avgNodes = mapNodes.length ? Math.round(mapNodes.reduce((a, b) => a + b, 0) / mapNodes.length) : 0;
      const avgPathLen = mapPathLengths.length ? (mapPathLengths.reduce((a, b) => a + b, 0) / mapPathLengths.length) : 0;
      const avgEfficiency = mapEfficiencies.length ? (mapEfficiencies.reduce((a, b) => a + b, 0) / mapEfficiencies.length) : 0;
      const successRate = (successCount / runsPerMap) * 100;

      benchmarkResults.push({
        mapId: mapItem.id,
        mapName: mapItem.name,
        obstaclesCount: mapItem.obstacles.length,
        successRate,
        avgTime,
        avgNodes,
        avgPathLen,
        avgEfficiency
      });
    }

    // Complete Progress
    benchmarkProgressBar.style.width = '100%';
    benchmarkProgressPercent.textContent = '100%';
    benchmarkProgressStatus.textContent = 'Benchmark evaluation complete!';

    // Render Table
    renderBenchmarkTable(benchmarkResults, runsPerMap);

    lastBenchmarkData = benchmarkResults;
    startBenchmarkBtn.disabled = false;
    exportCsvBtn.disabled = false;
  });

  function renderBenchmarkTable(results, runsCount) {
    let html = '';
    let totTime = 0;
    let totSuccess = 0;
    let totNodes = 0;
    let totEff = 0;

    results.forEach(res => {
      totTime += res.avgTime;
      totSuccess += res.successRate;
      totNodes += res.avgNodes;
      totEff += res.avgEfficiency;

      html += `
        <tr>
          <td><strong>Map ${res.mapId}:</strong> ${res.mapName}</td>
          <td>${res.obstaclesCount} items</td>
          <td><span style="color: ${res.successRate >= 90 ? 'var(--accent-green)' : 'var(--accent-yellow)'}">${res.successRate.toFixed(1)}%</span></td>
          <td>${res.avgTime.toFixed(2)} ms</td>
          <td>${res.avgNodes}</td>
          <td>${res.avgPathLen > 0 ? res.avgPathLen.toFixed(1) + ' px' : 'N/A'}</td>
          <td>${res.avgEfficiency > 0 ? (res.avgEfficiency * 100).toFixed(1) + '%' : 'N/A'}</td>
        </tr>
      `;
    });

    benchmarkTableBody.innerHTML = html;

    const n = results.length;
    overallAvgTime.textContent = `${(totTime / n).toFixed(2)} ms`;
    overallSuccessRate.textContent = `${(totSuccess / n).toFixed(1)}%`;
    overallAvgNodes.textContent = Math.round(totNodes / n);
    overallAvgEfficiency.textContent = `${((totEff / n) * 100).toFixed(1)}%`;

    summaryCardsGrid.style.display = 'grid';
  }

  // --- Export CSV ---
  exportCsvBtn.addEventListener('click', () => {
    if (!lastBenchmarkData) return;

    let csvContent = "data:text/csv;charset=utf-8,";
    csvContent += "Map ID,Map Name,Obstacles,Success Rate (%),Avg Time (ms),Avg Nodes,Avg Path Length (px),Path Efficiency (%)\n";

    lastBenchmarkData.forEach(r => {
      csvContent += `${r.mapId},"${r.mapName}",${r.obstaclesCount},${r.successRate.toFixed(1)},${r.avgTime.toFixed(2)},${r.avgNodes},${r.avgPathLen.toFixed(2)},${(r.avgEfficiency * 100).toFixed(2)}\n`;
    });

    const encodedUri = encodeURI(csvContent);
    const link = document.createElement("a");
    link.setAttribute("href", encodedUri);
    link.setAttribute("download", `rrt_benchmark_results_${Date.now()}.csv`);
    document.body.appendChild(link);
    link.click();
    document.body.removeChild(link);
  });

  // --- Initial Setup ---
  loadSelectedMap();
});
