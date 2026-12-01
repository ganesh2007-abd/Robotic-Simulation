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
  const algorithmSelect = document.getElementById('algorithmSelect');
  const compareBtn = document.getElementById('compareBtn');
  const comparisonLegend = document.getElementById('comparisonLegend');
  const mapFileInput = document.getElementById('mapFileInput');
  const mapImportHelp = document.querySelector('.map-import-help');
  const mapImportHelpToggle = mapImportHelp.querySelector('summary');
  let keepMapHelpOpen = false;
  mapImportHelp.addEventListener('pointerenter', event => {
    if (event.pointerType === 'mouse') mapImportHelp.open = true;
  });
  mapImportHelp.addEventListener('pointerleave', event => {
    if (event.pointerType === 'mouse' && !keepMapHelpOpen && !mapImportHelp.contains(document.activeElement)) mapImportHelp.open = false;
  });
  mapImportHelpToggle.addEventListener('focus', () => { mapImportHelp.open = true; });
  mapImportHelp.addEventListener('focusout', event => {
    if (!keepMapHelpOpen && !mapImportHelp.contains(event.relatedTarget)) mapImportHelp.open = false;
  });
  mapImportHelpToggle.addEventListener('click', event => {
    event.preventDefault();
    keepMapHelpOpen = !keepMapHelpOpen;
    mapImportHelp.open = keepMapHelpOpen;
  });
  mapImportHelp.addEventListener('keydown', event => {
    if (event.key === 'Escape') {
      keepMapHelpOpen = false;
      mapImportHelp.open = false;
      event.preventDefault();
    }
  });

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
  let importedMap = null;
  let comparisonResults = null;
  const algorithmColors = { RRT: '#22d3ee', BFS: '#f59e0b', DFS: '#a855f7', 'A*': '#22c55e' };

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
        statRobotStatus.textContent = `${algorithmSelect.value.toUpperCase()} exploring...`;
        canvasStatusText.textContent = `${algorithmSelect.options[algorithmSelect.selectedIndex].text} is planning a collision-free route...`;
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
        canvasStatusText.textContent = message || 'Success! The robot reached the goal.';
        break;
      case 'FAILED':
        statusPill.textContent = 'No Path Found';
        statusPill.classList.add('status-failed');
        startBtn.disabled = false;
        pauseBtn.disabled = true;
        statRobotStatus.textContent = 'Path Not Found';
        canvasStatusText.textContent = algorithmSelect.value === 'rrt'
          ? 'RRT did not find a path within the iteration limit. Try increasing the limit or changing the start and goal.'
          : `${algorithmSelect.options[algorithmSelect.selectedIndex].text} could not find a collision-free route on this map.`;
        break;
    }
  }

  function loadSelectedMap() {
    const val = mapSelect.value;
    if (val === 'imported' && importedMap) {
      currentMap = importedMap;
      mapBadge.textContent = 'Imported';
    } else if (val === 'custom') {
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
    comparisonResults = null;
    comparisonLegend.hidden = true;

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
    if (comparisonResults) drawComparison();
    else drawRobot();
  }

  function drawComparison() {
    comparisonResults.forEach(result => {
      const path = result.path;
      if (path.length > 1) {
        ctx.save(); ctx.strokeStyle = result.color; ctx.globalAlpha = 0.8; ctx.lineWidth = 3;
        ctx.beginPath(); ctx.moveTo(path[0].x, path[0].y);
        path.slice(1).forEach(p => ctx.lineTo(p.x, p.y)); ctx.stroke(); ctx.restore();
      }
      const r = result.robot;
      if (!r) return;
      ctx.save(); ctx.fillStyle = result.color; ctx.strokeStyle = '#fff'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(r.x, r.y, 8, 0, Math.PI * 2); ctx.fill(); ctx.stroke(); ctx.restore();
    });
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

    if (comparisonResults) {
      const speedLevel = parseInt(animSpeedInput.value);
      const speed = speedLevel === 1 ? 1.5 : speedLevel === 2 ? 2.5 : speedLevel === 3 ? 4 : speedLevel === 4 ? 6 : 9;
      comparisonResults.forEach(result => {
        const r = result.robot;
        if (!r || r.index >= result.path.length - 1) return;
        const a = result.path[r.index], b = result.path[r.index + 1];
        const distance = Math.hypot(b.x - a.x, b.y - a.y);
        r.progress += speed;
        if (r.progress >= distance) { r.x = b.x; r.y = b.y; r.index++; r.progress = 0; }
        else { const t = r.progress / distance; r.x = a.x + (b.x-a.x)*t; r.y = a.y + (b.y-a.y)*t; }
      });
      const moving = comparisonResults.filter(item => item.robot);
      const progress = moving.length ? moving.reduce((sum, item) => sum + (item.robot.index + item.robot.progress / Math.max(1, Math.hypot(item.path[Math.min(item.robot.index + 1, item.path.length - 1)].x - item.path[item.robot.index].x, item.path[Math.min(item.robot.index + 1, item.path.length - 1)].y - item.path[item.robot.index].y))) / (item.path.length - 1), 0) / moving.length : 1;
      statProgress.textContent = `${Math.round(progress * 100)}%`;
      render();
      if (comparisonResults.some(item => item.robot && item.robot.index < item.path.length - 1)) animFrameId = requestAnimationFrame(runSimulationLoop);
      else {
        const failed = comparisonResults.filter(item => !item.path.length).map(item => item.name);
        updateStatus('SUCCESS', failed.length ? `Routes completed; no path was found by ${failed.join(', ')}.` : '🎉 All four robots completed their planned routes.');
      }
      return;
    }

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

      comparisonResults = null;
      comparisonLegend.hidden = true;
      const algorithm = algorithmSelect.value;
      if (algorithm === 'rrt') {
        updateStatus('SEARCHING');
        animFrameId = requestAnimationFrame(runSimulationLoop);
      } else {
        const result = new GridPathPlanner({ width: logicalWidth, height: logicalHeight, obstacles: currentMap.obstacles, start: planner.start, goal: planner.goal, robotRadius: planner.robotRadius }).solve(algorithm);
        statComputeTime.textContent = `${result.timeMs.toFixed(1)} ms`;
        statNodes.textContent = result.expanded.toLocaleString();
        if (!result.success) { updateStatus('FAILED'); return; }
        robot.path = result.path; robot.pathIndex = 0; robot.segmentProgress = 0; robot.trail = [{ x: robot.x, y: robot.y }];
        const length = planner.computePathLength(result.path);
        statPathLen.textContent = `${length.toFixed(1)} px`;
        statEfficiency.textContent = `${(planner.getEfficiency(result.path) * 100).toFixed(1)}%`;
        statRobotStatus.textContent = `${algorithm.toUpperCase()} planned`;
        updateStatus('NAVIGATING');
        animFrameId = requestAnimationFrame(runSimulationLoop);
      }
    }
  });

  compareBtn.addEventListener('click', () => {
    if (animFrameId) cancelAnimationFrame(animFrameId);
    planner.init();
    updateStatus('SEARCHING');
    const results = [];
    const rrt = new RRTPlanner({ width: logicalWidth, height: logicalHeight, stepSize: parseInt(stepSizeInput.value), goalBias: parseInt(goalBiasInput.value) / 100, maxIterations: parseInt(maxIterInput.value), robotRadius: 6, start: planner.start, goal: planner.goal, obstacles: currentMap.obstacles });
    const rrtResult = rrt.solveSync();
    results.push({ name: 'RRT', color: algorithmColors.RRT, path: rrtResult.success ? (smoothPathCheck.checked ? rrtResult.smoothedPath : rrtResult.rawPath) : [], timeMs: rrtResult.timeMs, expanded: rrtResult.nodesCount });
    [['BFS','bfs'],['DFS','dfs'],['A*','astar']].forEach(([name, key]) => {
      const result = new GridPathPlanner({ width: logicalWidth, height: logicalHeight, obstacles: currentMap.obstacles, start: planner.start, goal: planner.goal, robotRadius: 6 }).solve(key);
      results.push({ name, color: algorithmColors[name], path: result.success ? result.path : [], timeMs: result.timeMs, expanded: result.expanded });
    });
    comparisonResults = results.map(item => ({ ...item, robot: item.path.length ? { x: item.path[0].x, y: item.path[0].y, index: 0, progress: 0 } : null }));
    comparisonLegend.innerHTML = results.map(item => `<span><i style="background:${item.color}"></i>${item.name}${item.path.length ? '' : ' (no path)'}</span>`).join('');
    comparisonLegend.hidden = false;
    const csv = ['algorithm,success,planning_time_ms,expanded_nodes,path_length_px,path_efficiency_percent', ...results.map(item => {
      const length = planner.computePathLength(item.path), efficiency = planner.getEfficiency(item.path) * 100;
      return [item.name, item.path.length ? 'true' : 'false', item.timeMs.toFixed(3), item.expanded, length.toFixed(2), efficiency.toFixed(2)].join(',');
    })].join('\n');
    const link = document.createElement('a'); link.href = URL.createObjectURL(new Blob([csv], { type: 'text/csv' })); link.download = 'algorithm-comparison.csv'; link.click(); setTimeout(() => URL.revokeObjectURL(link.href), 1000);
    statComputeTime.textContent = `${Math.min(...results.map(item => item.timeMs)).toFixed(1)} ms fastest`;
    statNodes.textContent = results.map(item => `${item.name}: ${item.expanded}`).join(' · ');
    const successful = results.filter(item => item.path.length);
    const lengths = successful.map(item => planner.computePathLength(item.path));
    statPathLen.textContent = lengths.length ? `${Math.min(...lengths).toFixed(1)}–${Math.max(...lengths).toFixed(1)} px` : 'No routes';
    const efficiencies = successful.map(item => planner.getEfficiency(item.path));
    statEfficiency.textContent = efficiencies.length ? `${(efficiencies.reduce((sum, value) => sum + value, 0) / efficiencies.length * 100).toFixed(1)}% avg` : '—';
    statProgress.textContent = '0%';
    statRobotStatus.textContent = `${successful.length} robots navigating`;
    robotCoordsText.textContent = 'Robots: RRT · BFS · DFS · A*';
    const failed = results.filter(item => !item.path.length).map(item => item.name);
    canvasStatusText.textContent = `Four planners compared; CSV downloaded.${failed.length ? ` No route found by ${failed.join(', ')}.` : ''}`;
    animFrameId = requestAnimationFrame(runSimulationLoop);
  });

  mapFileInput.addEventListener('change', async event => {
    const file = event.target.files[0]; if (!file) return;
    try {
      let map;
      if (file.name.toLowerCase().endsWith('.json')) {
        const data = JSON.parse(await file.text());
        const source = data.map || data;
        map = { name: source.name || file.name, start: source.start || { x: 80, y: 80 }, goal: source.goal || { x: 880, y: 560 }, obstacles: (source.obstacles || []).map(o => ({ ...o, type: o.type || (o.r ? 'circle' : 'rect') })) };
      } else {
        const image = new Image(); image.src = URL.createObjectURL(file); await image.decode();
        const buffer = document.createElement('canvas'); buffer.width = image.naturalWidth; buffer.height = image.naturalHeight;
        const bctx = buffer.getContext('2d', { willReadFrequently: true }); bctx.drawImage(image, 0, 0);
        const pixels = bctx.getImageData(0, 0, buffer.width, buffer.height).data;
        const sx = buffer.width / logicalWidth, sy = buffer.height / logicalHeight, cell = 12, obstacles = [];
        for (let y = 0; y < logicalHeight; y += cell) {
          let runStart = null;
          for (let x = 0; x <= logicalWidth; x += cell) {
            let occupied = false;
            if (x < logicalWidth) {
              const px = Math.min(buffer.width - 1, Math.floor((x + cell/2) * sx)), py = Math.min(buffer.height - 1, Math.floor((y + cell/2) * sy)), i = (py * buffer.width + px) * 4;
              occupied = pixels[i + 3] > 100 && (pixels[i] + pixels[i+1] + pixels[i+2]) / 3 < 100;
              if (occupied && ((x + cell/2 - 80) ** 2 + (y + cell/2 - 80) ** 2 < 34 ** 2 || (x + cell/2 - 880) ** 2 + (y + cell/2 - 560) ** 2 < 34 ** 2)) occupied = false;
            }
            if (occupied && runStart === null) runStart = x;
            if (!occupied && runStart !== null) { obstacles.push({ type: 'rect', x: runStart, y, w: x - runStart, h: cell }); runStart = null; }
          }
        }
        URL.revokeObjectURL(image.src);
        map = { name: file.name, start: { x: 80, y: 80 }, goal: { x: 880, y: 560 }, obstacles };
      }
      if (!Array.isArray(map.obstacles) || !map.start || !map.goal) throw new Error('Map must include start, goal, and an obstacles array.');
      importedMap = map;
      let option = mapSelect.querySelector('option[value="imported"]');
      if (!option) { option = document.createElement('option'); option.value = 'imported'; mapSelect.append(option); }
      option.textContent = `Imported: ${map.name}`; mapSelect.value = 'imported'; loadSelectedMap();
      canvasStatusText.textContent = `Imported ${map.name} with ${map.obstacles.length} obstacles.`;
    } catch (error) { alert(`Could not import map: ${error.message}`); }
    event.target.value = '';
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
    } else if (mapSelect.value === 'imported' && importedMap) {
      planner.setStart(importedMap.start);
      planner.setGoal(importedMap.goal);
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
