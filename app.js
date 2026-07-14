// A.R.E.S. Simulator Engine
// Autonomous Robotic Execution & Sorting

// --- Simulation Constants & Config ---
const GRID_SIZE = 12;
const TILE_PX = 45;
const CANVAS_WIDTH = GRID_SIZE * TILE_PX;
const CANVAS_HEIGHT = GRID_SIZE * TILE_PX;

// Colors
const COLOR_GRID_BG = "#080d1a";
const COLOR_GRID_LINES = "rgba(59, 130, 246, 0.08)";
const COLOR_GRID_DOTS = "rgba(59, 130, 246, 0.15)";
const COLOR_OBSTACLE = "#1e293b";
const COLOR_OBSTACLE_BORDER = "#334155";
const COLOR_HUMAN = "#f59e0b";
const COLOR_CHARGER = "#3b82f6";
const COLOR_SHELF = "#475569";
const COLOR_SHELF_BORDER = "#64748b";

// Package color mapping
const PKG_COLORS = {
  red: { main: "rgba(239, 68, 68, 0.85)", glow: "rgba(239, 68, 68, 0.4)", text: "RED" },
  green: { main: "rgba(16, 185, 129, 0.85)", glow: "rgba(16, 185, 129, 0.4)", text: "GREEN" },
  blue: { main: "rgba(99, 102, 241, 0.85)", glow: "rgba(99, 102, 241, 0.4)", text: "BLUE" }
};

// --- Game State Variables ---
let canvas, ctx;
let isRunning = true;
let sysTime = 0; // Tick counter
let uptimeSeconds = 0;
let globalThroughputCount = 0;
let globalSortedPackages = { red: 0, green: 0, blue: 0 };
let globalMisSorted = 0;
let totalCollisions = 0;
let collisionsAvoided = 0;
let totalEnergySpent = 0.0; // Wh

// Grid mapping
// 0 = Empty, 1 = Charger, 2 = Shelf, 3 = Red Bin, 4 = Green Bin, 5 = Blue Bin
let gridLayout = Array(GRID_SIZE).fill(null).map(() => Array(GRID_SIZE).fill(0));
let placedObstacles = Array(GRID_SIZE).fill(null).map(() => Array(GRID_SIZE).fill(false)); // user placed blocks
let placedHumans = []; // objects with x, y, dx, dy (they move randomly!)

// Chargers
const CHARGERS = [
  { x: 2, y: 0, occupied: false },
  { x: 5, y: 0, occupied: false },
  { x: 8, y: 0, occupied: false }
];

// Bins (Bottom row)
const BINS = {
  red: { x: 2, y: 11 },
  green: { x: 5, y: 11 },
  blue: { x: 8, y: 11 }
};

// Setup chargers and bins in layout
CHARGERS.forEach(c => gridLayout[c.y][c.x] = 1);
gridLayout[BINS.red.y][BINS.red.x] = 3;
gridLayout[BINS.green.y][BINS.green.x] = 4;
gridLayout[BINS.blue.y][BINS.blue.x] = 5;

// Shelves setup
const SHELVES = [];
const shelfCols = [3, 4, 7, 8];
const shelfRows = [2, 3, 5, 6, 8, 9];

shelfCols.forEach(col => {
  shelfRows.forEach(row => {
    gridLayout[row][col] = 2; // Shelves
    SHELVES.push({ x: col, y: row, package: null });
  });
});

// Active Robots
let robots = [];
let selectedRobotId = null;

// User Tool state
let currentTool = "obstacle"; // "obstacle" or "human"

// Utility weights (derived from slider)
let w1 = 0.55; // Speed weight
let w2 = 0.35; // Safety weight
let w3 = 0.10; // Energy weight (fixed)

// Particles for sorting effects
let particles = [];

// --- Robot Class ---
class Robot {
  constructor(id, x, y, colorCode, amrColor) {
    this.id = id;
    this.x = x; // current grid X
    this.y = y; // current grid Y
    this.px = x * TILE_PX + TILE_PX / 2; // exact pixel coordinates
    this.py = y * TILE_PX + TILE_PX / 2;
    this.angle = 0; // rotation angle in radians
    
    this.colorCode = colorCode; // for styling AMR (e.g. Yellow, Violet)
    this.amrColor = amrColor;
    
    this.state = "IDLE"; // IDLE, MOVING_TO_SHELF, PICKING, MOVING_TO_BIN, SORTING, MOVING_TO_CHARGER, CHARGING
    this.package = null; // package currently carried
    this.battery = 80 + Math.random() * 20; // start battery %
    
    this.path = []; // list of {x, y}
    this.target = null; // {x, y}
    this.shelfRef = null; // reference to target shelf
    this.stepIndex = 0;
    
    // Physical state
    this.speed = 0.0;
    this.maxSpeed = 1.5; // modified by w1
    this.acceleration = 0.08;
    this.deceleration = 0.15;
    
    // PEAS sensors readings
    this.lidarReadings = Array(8).fill(0); // distance to obstacles in N, NE, E, SE, S, SW, W, NW directions
    this.cameraScan = "READY";
    this.rfidRead = `TILE_ID_${x}_${y}`;
    this.imuPitch = 0.0;
    this.imuRoll = 0.0;
    this.liftSpindleHeight = 0; // 0 to 100%
    this.conveyorAngle = 0; // degrees
    
    this.blockedCounter = 0;
    this.safetyStop = false;
  }

  update() {
    // Battery Drain
    if (this.state === "CHARGING") {
      this.battery = Math.min(100, this.battery + 0.6); // Charge
      if (this.battery >= 98) {
        this.state = "IDLE";
        addLog(this.id, "Battery fully charged. Resuming operations.");
      }
    } else {
      let drainRate = 0.03; // idle drain
      if (this.state.startsWith("MOVING")) drainRate = 0.08;
      if (this.package) drainRate = 0.14; // carrying package drains more
      
      // Speed weight impact on energy
      drainRate *= (1 + (w1 * 0.5)); // running faster drains faster
      
      this.battery = Math.max(0, this.battery - drainRate);
      totalEnergySpent += drainRate * 0.08; // accumulate Watt-hours
      
      // Auto-charge trigger
      if (this.battery < 20 && this.state !== "MOVING_TO_CHARGER" && this.state !== "CHARGING") {
        this.triggerCharging();
      }
    }

    // Adjust maxSpeed based on w1 (Speed weight)
    // w1 from 0 to 0.9. MaxSpeed goes from 0.8m/s to 2.5m/s
    this.maxSpeed = 0.8 + (w1 / 0.9) * 1.7;

    // Movement Logic
    if (this.state === "CHARGING") {
      this.speed = 0.0;
      return;
    }

    if (this.path.length > 0 && this.stepIndex < this.path.length) {
      let nextNode = this.path[this.stepIndex];
      let targetPx = nextNode.x * TILE_PX + TILE_PX / 2;
      let targetPy = nextNode.y * TILE_PX + TILE_PX / 2;
      
      // Check collision along the path
      let obstacleInWay = this.checkCollisionAhead(nextNode);
      
      if (obstacleInWay) {
        this.safetyStop = true;
        this.blockedCounter++;
        this.speed = Math.max(0, this.speed - this.deceleration); // slow down immediately
        
        if (this.blockedCounter > 25) { // If blocked for too long, try recalculating path
          collisionsAvoided++;
          document.getElementById("stat-collisions-avoided").innerText = collisionsAvoided;
          addLog(this.id, "Obstacle detected on path. Recalculating route...");
          this.recalculatePath();
          this.blockedCounter = 0;
        }
        return;
      } else {
        this.safetyStop = false;
        this.blockedCounter = 0;
      }

      // Smooth movement towards pixel target
      let dx = targetPx - this.px;
      let dy = targetPy - this.py;
      let dist = Math.sqrt(dx*dx + dy*dy);
      
      if (dist > 2) {
        // Accelerate
        this.speed = Math.min(this.maxSpeed, this.speed + this.acceleration);
        
        // Move robot
        this.px += (dx / dist) * this.speed;
        this.py += (dy / dist) * this.speed;
        
        // Smoothly rotate to face direction
        let targetAngle = Math.atan2(dy, dx);
        let angleDiff = targetAngle - this.angle;
        
        // Normalize angle difference to -PI to PI
        angleDiff = Math.atan2(Math.sin(angleDiff), Math.cos(angleDiff));
        this.angle += angleDiff * 0.18;
        
        // IMU minor vibrations
        this.imuPitch = (Math.random() - 0.5) * (this.speed * 0.3);
        this.imuRoll = (Math.random() - 0.5) * (this.speed * 0.3);
      } else {
        // Reached next node in grid
        this.x = nextNode.x;
        this.y = nextNode.y;
        this.rfidRead = `TILE_ID_${this.x}_${this.y}`;
        this.stepIndex++;
        
        // End of path check
        if (this.stepIndex >= this.path.length) {
          this.path = [];
          this.speed = 0;
          this.handleDestinationArrival();
        }
      }
    } else {
      // Idle state behavior - fetch new task
      this.speed = 0;
      if (this.state === "IDLE") {
        this.fetchNewSortingTask();
      }
    }

    // Update actuator details
    this.updateActuators();
    
    // Simulate LiDAR sensors
    this.simulateLidar();
  }

  checkCollisionAhead(nextNode) {
    // 1. Check user-placed obstacles
    if (placedObstacles[nextNode.y][nextNode.x]) return true;

    // 2. Check human positions (dynamic obstacle)
    for (let h of placedHumans) {
      let dx = h.x - nextNode.x;
      let dy = h.y - nextNode.y;
      let safetyRadius = (w2 > 0.55) ? 2 : 1; // safety clearance based on w2
      if (Math.abs(dx) < safetyRadius && Math.abs(dy) < safetyRadius) {
        return true;
      }
    }

    // 3. Check other robots in the same grid node
    for (let other of robots) {
      if (other.id === this.id) continue;
      
      // If other robot occupies the node
      if (other.x === nextNode.x && other.y === nextNode.y) {
        return true;
      }
      
      // Head-on collision check on path
      if (other.path.length > 0 && other.stepIndex < other.path.length) {
        let otherNextNode = other.path[other.stepIndex];
        if (otherNextNode.x === nextNode.x && otherNextNode.y === nextNode.y) {
          // If we have lower priority (e.g. alphabetical ID), we wait
          if (this.id > other.id) {
            return true;
          }
        }
      }
    }

    return false;
  }

  recalculatePath() {
    if (!this.target) return;
    this.path = findAStarPath(this.x, this.y, this.target.x, this.target.y, this);
    this.stepIndex = 0;
    if (this.path.length === 0) {
      // If no path, go idle and try again later
      this.state = "IDLE";
      this.target = null;
    }
  }

  triggerCharging() {
    this.state = "MOVING_TO_CHARGER";
    this.package = null; // drop package if any (returns to shelf in simulation)
    if (this.shelfRef) {
      this.shelfRef.package = null;
      this.shelfRef = null;
    }
    
    // Find closest free charger
    let bestCharger = null;
    let minDist = 999;
    
    CHARGERS.forEach(c => {
      let dist = Math.abs(c.x - this.x) + Math.abs(c.y - this.y);
      if (dist < minDist) {
        minDist = dist;
        bestCharger = c;
      }
    });

    if (bestCharger) {
      this.target = { x: bestCharger.x, y: bestCharger.y };
      this.path = findAStarPath(this.x, this.y, this.target.x, this.target.y, this);
      this.stepIndex = 0;
      addLog(this.id, `Battery critical (${Math.round(this.battery)}%). Routing to Charger at (${bestCharger.x}, ${bestCharger.y}).`);
    } else {
      this.state = "IDLE"; // wait
    }
  }

  fetchNewSortingTask() {
    // Look for shelves with packages
    let availableShelves = SHELVES.filter(s => s.package !== null && s.package.reservedBy === null);
    
    if (availableShelves.length > 0) {
      // Find closest shelf
      let closestShelf = null;
      let minDist = 999;
      
      availableShelves.forEach(s => {
        let dist = Math.abs(s.x - this.x) + Math.abs(s.y - this.y);
        if (dist < minDist) {
          minDist = dist;
          closestShelf = s;
        }
      });
      
      if (closestShelf) {
        closestShelf.package.reservedBy = this.id;
        this.shelfRef = closestShelf;
        this.target = { x: closestShelf.x, y: closestShelf.y };
        this.state = "MOVING_TO_SHELF";
        this.path = findAStarPath(this.x, this.y, this.target.x, this.target.y, this);
        this.stepIndex = 0;
        addLog(this.id, `Task assigned: Fetch package from Shelf (${closestShelf.x}, ${closestShelf.y}).`);
      }
    }
  }

  handleDestinationArrival() {
    if (this.state === "MOVING_TO_SHELF") {
      this.state = "PICKING";
      this.speed = 0;
      addLog(this.id, "Reached inventory pod. Aligning and lifting shelf...");
      
      // Simulate physical lift actuator
      let timer = 0;
      let pickInterval = setInterval(() => {
        timer += 20;
        this.liftSpindleHeight = timer;
        if (timer >= 100) {
          clearInterval(pickInterval);
          
          // Complete pick
          if (this.shelfRef && this.shelfRef.package) {
            this.package = this.shelfRef.package;
            this.shelfRef.package = null; // removed from shelf
            this.shelfRef = null;
            
            // Scan color using simulated Camera
            this.cameraScan = `COLOR: ${PKG_COLORS[this.package.color].text} (BARCODE: #${Math.floor(1000 + Math.random()*9000)})`;
            
            // Re-route to correct sorting bin
            let bin = BINS[this.package.color];
            this.target = { x: bin.x, y: bin.y };
            this.state = "MOVING_TO_BIN";
            this.path = findAStarPath(this.x, this.y, this.target.x, this.target.y, this);
            this.stepIndex = 0;
            addLog(this.id, `Package barcode scanned. Routing to ${this.package.color.toUpperCase()} Sorting Bin (${bin.x}, ${bin.y}).`);
          } else {
            // Error fallback
            this.state = "IDLE";
            this.target = null;
          }
        }
      }, 100);
    }
    else if (this.state === "MOVING_TO_BIN") {
      this.state = "SORTING";
      this.speed = 0;
      addLog(this.id, "Arrived at sorting bin. Tilting sorter tray...");
      
      // Sorter Tray Tilt Actuator animation
      let angle = 0;
      let sortInterval = setInterval(() => {
        angle += 5;
        this.conveyorAngle = angle;
        if (angle >= 45) {
          clearInterval(sortInterval);
          
          // Trigger drop particles
          spawnSortingParticles(this.px, this.py, this.package.color);
          
          // Check accuracy & record metric
          let currentTileType = gridLayout[this.y][this.x];
          let expectedTileType = (this.package.color === "red") ? 3 : (this.package.color === "green") ? 4 : 5;
          
          if (currentTileType === expectedTileType) {
            globalSortedPackages[this.package.color]++;
            document.getElementById(`pkg-${this.package.color}-count`).innerText = globalSortedPackages[this.package.color];
            globalThroughputCount++;
          } else {
            globalMisSorted++;
          }
          
          // Update Global stats
          updateSystemMetrics();
          
          addLog(this.id, `Successfully sorted ${this.package.color.toUpperCase()} package.`);
          
          // Retract tray
          this.conveyorAngle = 0;
          this.liftSpindleHeight = 0;
          this.package = null;
          this.state = "IDLE";
          this.target = null;
          this.cameraScan = "READY";
        }
      }, 40);
    }
    else if (this.state === "MOVING_TO_CHARGER") {
      this.state = "CHARGING";
      this.speed = 0;
      addLog(this.id, "Connected to charging dock. Charging battery...");
    }
  }

  updateActuators() {
    if (this.speed > 0) {
      let baseRPM = Math.round(this.speed * 300);
      // differential steering RPM adjustment
      this.leftMotorRPM = baseRPM;
      this.rightMotorRPM = baseRPM;
    } else {
      this.leftMotorRPM = 0;
      this.rightMotorRPM = 0;
    }
  }

  simulateLidar() {
    const checkDirections = [
      { dx: 0, dy: -1 },  // N
      { dx: 1, dy: -1 },  // NE
      { dx: 1, dy: 0 },   // E
      { dx: 1, dy: 1 },   // SE
      { dx: 0, dy: 1 },   // S
      { dx: -1, dy: 1 },  // SW
      { dx: -1, dy: 0 },  // W
      { dx: -1, dy: -1 }  // NW
    ];

    for (let i = 0; i < 8; i++) {
      let dir = checkDirections[i];
      let dist = 0;
      let currX = this.x;
      let currY = this.y;
      
      // Cast ray up to 5 tiles
      while (dist < 5) {
        currX += dir.dx;
        currY += dir.dy;
        dist++;
        
        // Bounds check
        if (currX < 0 || currX >= GRID_SIZE || currY < 0 || currY >= GRID_SIZE) {
          break;
        }
        
        // Static obstacle/shelves
        if (placedObstacles[currY][currX] || (gridLayout[currY][currX] === 2 && this.state !== "MOVING_TO_SHELF")) {
          break;
        }

        // Dynamic human obstacle
        let humanHit = false;
        for (let h of placedHumans) {
          if (h.x === currX && h.y === currY) {
            humanHit = true;
            break;
          }
        }
        if (humanHit) break;
      }
      
      // convert to simulated meters
      this.lidarReadings[i] = dist * 0.8;
    }
  }
}

// --- Pathfinding: A* Algorithm ---
function findAStarPath(startX, startY, endX, endY, robotRef) {
  let openList = [];
  let closedList = Array(GRID_SIZE).fill(null).map(() => Array(GRID_SIZE).fill(false));
  
  let startNode = {
    x: startX,
    y: startY,
    g: 0,
    h: Math.abs(endX - startX) + Math.abs(endY - startY),
    f: 0,
    parent: null
  };
  startNode.f = startNode.g + startNode.h;
  openList.push(startNode);
  
  while (openList.length > 0) {
    // Get node with lowest f
    openList.sort((a, b) => a.f - b.f);
    let current = openList.shift();
    
    closedList[current.y][current.x] = true;
    
    // Found target
    if (current.x === endX && current.y === endY) {
      let path = [];
      let curr = current;
      while (curr.parent !== null) {
        path.push({ x: curr.x, y: curr.y });
        curr = curr.parent;
      }
      return path.reverse(); // Return path from start to end (excluding start itself)
    }
    
    // Generate neighbors
    const directions = [
      { dx: 0, dy: -1 }, // Up
      { dx: 1, dy: 0 },  // Right
      { dx: 0, dy: 1 },  // Down
      { dx: -1, dy: 0 }  // Left
    ];
    
    for (let dir of directions) {
      let nx = current.x + dir.dx;
      let ny = current.y + dir.dy;
      
      // Check grid boundaries
      if (nx < 0 || nx >= GRID_SIZE || ny < 0 || ny >= GRID_SIZE) continue;
      
      // Check closed list
      if (closedList[ny][nx]) continue;
      
      // Check obstacles
      let isObstacle = placedObstacles[ny][nx];
      
      // Shelves are obstacles unless they are the target cell for picking
      if (gridLayout[ny][nx] === 2 && !(nx === endX && ny === endY)) {
        isObstacle = true;
      }
      
      // Other robots are treated as obstacles to find path around them if safety weight is high
      if (w2 > 0.5) {
        for (let r of robots) {
          if (r.id !== robotRef.id && r.x === nx && r.y === ny) {
            isObstacle = true;
            break;
          }
        }
      }

      if (isObstacle) continue;
      
      let gScore = current.g + 1;
      let hScore = Math.abs(endX - nx) + Math.abs(endY - ny);
      let fScore = gScore + hScore;
      
      // Check if neighbor already in open list with lower g
      let existingNode = openList.find(n => n.x === nx && n.y === ny);
      if (existingNode && existingNode.g <= gScore) continue;
      
      if (!existingNode) {
        openList.push({
          x: nx,
          y: ny,
          g: gScore,
          h: hScore,
          f: fScore,
          parent: current
        });
      } else {
        existingNode.g = gScore;
        existingNode.f = fScore;
        existingNode.parent = current;
      }
    }
  }
  
  return []; // Return empty if no path
}

// --- Particles System ---
function spawnSortingParticles(x, y, color) {
  let colorHex = (color === "red") ? "#ef4444" : (color === "green") ? "#10b981" : "#6366f1";
  for (let i = 0; i < 15; i++) {
    particles.push({
      x: x,
      y: y + TILE_PX/2,
      vx: (Math.random() - 0.5) * 4,
      vy: -Math.random() * 3 - 1,
      alpha: 1,
      color: colorHex,
      size: Math.random() * 3 + 2
    });
  }
}

function updateAndDrawParticles() {
  for (let i = particles.length - 1; i >= 0; i--) {
    let p = particles[i];
    p.x += p.vx;
    p.y += p.vy;
    p.vy += 0.1; // gravity
    p.alpha -= 0.03;
    
    if (p.alpha <= 0) {
      particles.splice(i, 1);
    } else {
      ctx.save();
      ctx.globalAlpha = p.alpha;
      ctx.fillStyle = p.color;
      ctx.beginPath();
      ctx.arc(p.x, p.y, p.size, 0, Math.PI*2);
      ctx.fill();
      ctx.restore();
    }
  }
}

// --- UI Logging Functions ---
function addLog(source, message) {
  const logContainer = document.getElementById("system-logs");
  const timeStr = new Date().toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
  
  const entry = document.createElement("div");
  entry.className = "log-entry";
  entry.innerHTML = `<span class="log-time">[${timeStr}]</span><span class="log-source" style="font-weight:700;color:var(--color-primary);">[${source}]</span> <span class="log-msg">${message}</span>`;
  
  logContainer.appendChild(entry);
  logContainer.scrollTop = logContainer.scrollHeight;
  
  // Truncate logs if too long
  while (logContainer.children.length > 50) {
    logContainer.removeChild(logContainer.firstChild);
  }
}

// --- Main Simulation Loop ---
function init() {
  canvas = document.getElementById("sim-canvas");
  canvas.width = CANVAS_WIDTH;
  canvas.height = CANVAS_HEIGHT;
  ctx = canvas.getContext("2d");
  
  // Register Canvas event click
  canvas.addEventListener("click", handleCanvasClick);
  canvas.addEventListener("dblclick", handleCanvasDblClick);
  
  // Setup Sliders and buttons
  setupUIEventListeners();
  
  // Initialize standard Fleet
  spawnRobot("AMR-01", 1, 1, "yellow", "#fbbf24");
  spawnRobot("AMR-02", 5, 1, "teal", "#06b6d4");
  spawnRobot("AMR-03", 9, 1, "violet", "#a855f7");
  
  // Selected AMR
  selectedRobotId = robots[0].id;
  updateDiagnosticsPanel();
  
  // Start loop
  animate();
  
  // Spawn packages periodically
  setInterval(spawnPackagesOnShelves, 4000);
  spawnPackagesOnShelves(); // Initial spawn
  
  // System uptime timer
  setInterval(() => {
    if (isRunning) {
      uptimeSeconds++;
      let m = Math.floor(uptimeSeconds / 60).toString().padStart(2, '0');
      let s = (uptimeSeconds % 60).toString().padStart(2, '0');
      document.getElementById("sys-uptime").innerText = `${m}:${s}`;
    }
  }, 1000);
}

function animate() {
  if (isRunning) {
    sysTime++;
    updateState();
  }
  
  drawWarehouseGrid();
  updateAndDrawParticles();
  
  if (selectedRobotId) {
    updateDiagnosticsPanel();
    drawLidarVisual();
  }
  
  requestAnimationFrame(animate);
}

function updateState() {
  // Update robots
  robots.forEach(r => r.update());
  
  // Update humans movement
  placedHumans.forEach(h => {
    if (sysTime % 25 === 0) { // change direction occasionally
      if (Math.random() < 0.3) {
        h.dx = Math.floor(Math.random() * 3) - 1; // -1, 0, 1
        h.dy = Math.floor(Math.random() * 3) - 1;
      }
    }
    
    // Slow movements
    if (sysTime % 12 === 0) {
      let nx = h.x + h.dx;
      let ny = h.y + h.dy;
      
      // Boundary check & shelf collision
      if (nx >= 0 && nx < GRID_SIZE && ny >= 0 && ny < GRID_SIZE && 
          !placedObstacles[ny][nx] && gridLayout[ny][nx] !== 2) {
        h.x = nx;
        h.y = ny;
      } else {
        h.dx = -h.dx;
        h.dy = -h.dy;
      }
    }
  });

  // Collision detection between robots or robots/humans
  checkActualCollisions();
}

function checkActualCollisions() {
  for (let i = 0; i < robots.length; i++) {
    let r1 = robots[i];
    
    // 1. Robot to Human
    placedHumans.forEach(h => {
      let dist = Math.sqrt(Math.pow(r1.px - (h.x*TILE_PX + TILE_PX/2), 2) + Math.pow(r1.py - (h.y*TILE_PX + TILE_PX/2), 2));
      if (dist < 18) { // crash radius
        totalCollisions++;
        document.getElementById("stat-collisions").innerText = totalCollisions;
        addLog(r1.id, `CRITICAL SAFETY FAULT: Collision with human picker at Grid(${h.x}, ${h.y})!`);
        triggerSystemEmergency();
      }
    });

    // 2. Robot to Robot
    for (let j = i + 1; j < robots.length; j++) {
      let r2 = robots[j];
      let dist = Math.sqrt(Math.pow(r1.px - r2.px, 2) + Math.pow(r1.py - r2.py, 2));
      if (dist < 20) {
        totalCollisions++;
        document.getElementById("stat-collisions").innerText = totalCollisions;
        addLog("SYSTEM", `SAFETY VIOLATION: Physical collision between ${r1.id} and ${r2.id}!`);
        triggerSystemEmergency();
      }
    }
  }
}

function triggerSystemEmergency() {
  document.getElementById("sys-state").innerText = "EMERGENCY";
  document.getElementById("sys-state").className = "bubble-value text-red";
  
  // Flash status red
  setTimeout(() => {
    document.getElementById("sys-state").innerText = "NOMINAL";
    document.getElementById("sys-state").className = "bubble-value text-green";
  }, 3000);
}

// --- Draw Functions ---
function drawWarehouseGrid() {
  // Clear
  ctx.fillStyle = COLOR_GRID_BG;
  ctx.fillRect(0, 0, CANVAS_WIDTH, CANVAS_HEIGHT);
  
  // Draw grid lines
  ctx.strokeStyle = COLOR_GRID_LINES;
  ctx.lineWidth = 1;
  for (let i = 0; i <= GRID_SIZE; i++) {
    // vertical
    ctx.beginPath();
    ctx.moveTo(i * TILE_PX, 0);
    ctx.lineTo(i * TILE_PX, CANVAS_HEIGHT);
    ctx.stroke();
    // horizontal
    ctx.beginPath();
    ctx.moveTo(0, i * TILE_PX);
    ctx.lineTo(CANVAS_WIDTH, i * TILE_PX);
    ctx.stroke();
  }
  
  // Draw navigational grid intersections (dots/QR markers)
  ctx.fillStyle = COLOR_GRID_DOTS;
  for (let x = 0; x < GRID_SIZE; x++) {
    for (let y = 0; y < GRID_SIZE; y++) {
      ctx.beginPath();
      ctx.arc(x * TILE_PX + TILE_PX/2, y * TILE_PX + TILE_PX/2, 2, 0, Math.PI*2);
      ctx.fill();
    }
  }
  
  // Draw elements
  for (let x = 0; x < GRID_SIZE; x++) {
    for (let y = 0; y < GRID_SIZE; y++) {
      let type = gridLayout[y][x];
      
      // Charging Stations
      if (type === 1) {
        ctx.fillStyle = "rgba(59, 130, 246, 0.15)";
        ctx.fillRect(x * TILE_PX + 2, y * TILE_PX + 2, TILE_PX - 4, TILE_PX - 4);
        ctx.strokeStyle = COLOR_CHARGER;
        ctx.lineWidth = 2;
        ctx.strokeRect(x * TILE_PX + 4, y * TILE_PX + 4, TILE_PX - 8, TILE_PX - 8);
        
        // draw charger icon
        ctx.fillStyle = COLOR_CHARGER;
        ctx.font = "14px Arial";
        ctx.fillText("⚡", x * TILE_PX + 15, y * TILE_PX + 28);
      }
      // Shelves
      else if (type === 2) {
        ctx.fillStyle = COLOR_SHELF;
        ctx.fillRect(x * TILE_PX + 6, y * TILE_PX + 6, TILE_PX - 12, TILE_PX - 12);
        ctx.strokeStyle = COLOR_SHELF_BORDER;
        ctx.lineWidth = 1;
        ctx.strokeRect(x * TILE_PX + 6, y * TILE_PX + 6, TILE_PX - 12, TILE_PX - 12);
        
        // shelf slots
        ctx.strokeStyle = "rgba(255,255,255,0.15)";
        ctx.beginPath();
        ctx.moveTo(x * TILE_PX + 6, y * TILE_PX + TILE_PX/2);
        ctx.lineTo(x * TILE_PX + TILE_PX - 6, y * TILE_PX + TILE_PX/2);
        ctx.stroke();

        // Draw package on shelf if present
        let shelf = SHELVES.find(s => s.x === x && s.y === y);
        if (shelf && shelf.package) {
          let pkg = shelf.package;
          ctx.fillStyle = PKG_COLORS[pkg.color].main;
          ctx.fillRect(x * TILE_PX + 12, y * TILE_PX + 12, TILE_PX - 24, TILE_PX - 24);
          ctx.strokeStyle = "#ffffff";
          ctx.lineWidth = 1;
          ctx.strokeRect(x * TILE_PX + 12, y * TILE_PX + 12, TILE_PX - 24, TILE_PX - 24);
        }
      }
      // Sorting Bins (Red, Green, Blue)
      else if (type === 3) {
        drawBinCell(x, y, "#ef4444", "RED");
      }
      else if (type === 4) {
        drawBinCell(x, y, "#10b981", "GRN");
      }
      else if (type === 5) {
        drawBinCell(x, y, "#6366f1", "BLU");
      }
      
      // User placed static obstacles
      if (placedObstacles[y][x]) {
        ctx.fillStyle = COLOR_OBSTACLE;
        ctx.fillRect(x * TILE_PX + 2, y * TILE_PX + 2, TILE_PX - 4, TILE_PX - 4);
        ctx.strokeStyle = COLOR_OBSTACLE_BORDER;
        ctx.lineWidth = 2;
        ctx.strokeRect(x * TILE_PX + 4, y * TILE_PX + 4, TILE_PX - 8, TILE_PX - 8);
        
        // Draw stripes inside obstacle
        ctx.strokeStyle = "rgba(245, 158, 11, 0.4)";
        ctx.lineWidth = 2;
        ctx.beginPath();
        for (let k = 0; k < TILE_PX; k += 10) {
          ctx.moveTo(x * TILE_PX + k, y * TILE_PX);
          ctx.lineTo(x * TILE_PX, y * TILE_PX + k);
          ctx.moveTo(x * TILE_PX + TILE_PX, y * TILE_PX + k);
          ctx.lineTo(x * TILE_PX + k, y * TILE_PX + TILE_PX);
        }
        ctx.stroke();
      }
    }
  }

  // Draw Humans (dynamic obstacles)
  placedHumans.forEach(h => {
    let px = h.x * TILE_PX + TILE_PX/2;
    let py = h.y * TILE_PX + TILE_PX/2;
    
    // Pulse circle
    ctx.fillStyle = "rgba(245, 158, 11, 0.2)";
    ctx.beginPath();
    ctx.arc(px, py, 18 + Math.sin(sysTime * 0.15) * 4, 0, Math.PI*2);
    ctx.fill();
    
    // Inner body
    ctx.fillStyle = COLOR_HUMAN;
    ctx.beginPath();
    ctx.arc(px, py, 8, 0, Math.PI*2);
    ctx.fill();
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1;
    ctx.stroke();
    
    // draw label
    ctx.fillStyle = "#ffffff";
    ctx.font = "8px Arial";
    ctx.fillText("HUMAN", px - 16, py - 12);
  });

  // Draw Robot paths
  robots.forEach(r => {
    if (r.path.length > 0) {
      ctx.strokeStyle = r.amrColor;
      ctx.lineWidth = 2;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(r.px, r.py);
      for (let s = r.stepIndex; s < r.path.length; s++) {
        let node = r.path[s];
        ctx.lineTo(node.x * TILE_PX + TILE_PX / 2, node.y * TILE_PX + TILE_PX / 2);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }
  });

  // Draw Robots
  robots.forEach(r => {
    ctx.save();
    ctx.translate(r.px, r.py);
    ctx.rotate(r.angle);
    
    // Draw lidar beam if selected
    if (r.id === selectedRobotId) {
      ctx.strokeStyle = "rgba(59, 130, 246, 0.25)";
      ctx.lineWidth = 0.5;
      
      // Draw radar sweep visualizer
      ctx.fillStyle = "rgba(59, 130, 246, 0.05)";
      ctx.beginPath();
      ctx.arc(0, 0, 120, 0, Math.PI*2);
      ctx.fill();
    }
    
    // Draw AMR chassis
    ctx.fillStyle = r.amrColor;
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.5;
    
    // Circular Kiva robot chassis
    ctx.beginPath();
    ctx.arc(0, 0, 16, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    
    // Draw directional indicator (front wedge)
    ctx.fillStyle = "#1e293b";
    ctx.beginPath();
    ctx.moveTo(8, -4);
    ctx.lineTo(14, 0);
    ctx.lineTo(8, 4);
    ctx.closePath();
    ctx.fill();
    
    // Draw package on robot deck if carried
    if (r.package) {
      ctx.fillStyle = PKG_COLORS[r.package.color].main;
      ctx.fillRect(-8, -8, 16, 16);
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1;
      ctx.strokeRect(-8, -8, 16, 16);
    }
    
    // Highlight if selected
    if (r.id === selectedRobotId) {
      ctx.strokeStyle = "#3b82f6";
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(0, 0, 21, 0, Math.PI*2);
      ctx.stroke();
    }

    ctx.restore();
    
    // Draw text identifier
    ctx.fillStyle = (r.id === selectedRobotId) ? "#3b82f6" : "#ffffff";
    ctx.font = "bold 9px var(--font-mono)";
    ctx.fillText(r.id, r.px - 16, r.py - 24);
  });
}

function drawBinCell(x, y, borderHex, labelText) {
  ctx.fillStyle = "rgba(15, 23, 42, 0.7)";
  ctx.fillRect(x * TILE_PX + 2, y * TILE_PX + 2, TILE_PX - 4, TILE_PX - 4);
  ctx.strokeStyle = borderHex;
  ctx.lineWidth = 3;
  ctx.strokeRect(x * TILE_PX + 2, y * TILE_PX + 2, TILE_PX - 4, TILE_PX - 4);
  
  ctx.fillStyle = borderHex;
  ctx.font = "bold 11px Arial";
  ctx.fillText(labelText, x * TILE_PX + 10, y * TILE_PX + 22);
  ctx.font = "9px Arial";
  ctx.fillText("BIN", x * TILE_PX + 14, y * TILE_PX + 34);
}

// --- Spawn Functions ---
function spawnRobot(id, x, y, colorCode, amrColor) {
  let newAMR = new Robot(id, x, y, colorCode, amrColor);
  robots.push(newAMR);
  addLog("SYSTEM", `Commissioned active agent ${id} at Grid(${x}, ${y}).`);
  
  // Re-build UI fleet list
  rebuildAMRListUI();
}

function spawnPackagesOnShelves() {
  // Find empty shelves
  let emptyShelves = SHELVES.filter(s => s.package === null);
  
  if (emptyShelves.length > 0 && Math.random() < 0.8) {
    // Choose random shelf
    let shelf = emptyShelves[Math.floor(Math.random() * emptyShelves.length)];
    
    // Choose random destination color
    const colors = ["red", "green", "blue"];
    let color = colors[Math.floor(Math.random() * 3)];
    
    shelf.package = {
      id: Math.floor(Math.random() * 10000),
      color: color,
      reservedBy: null
    };
  }
}

// --- UI Management ---
function setupUIEventListeners() {
  // Buttons
  document.getElementById("btn-pause").addEventListener("click", () => {
    isRunning = !isRunning;
    document.getElementById("btn-pause").innerText = isRunning ? "Pause" : "Resume";
    document.getElementById("btn-pause").className = isRunning ? "btn btn-warning" : "btn btn-primary";
  });
  
  document.getElementById("btn-reset").addEventListener("click", () => {
    robots = [];
    placedObstacles = Array(GRID_SIZE).fill(null).map(() => Array(GRID_SIZE).fill(false));
    placedHumans = [];
    particles = [];
    globalThroughputCount = 0;
    globalSortedPackages = { red: 0, green: 0, blue: 0 };
    totalCollisions = 0;
    collisionsAvoided = 0;
    totalEnergySpent = 0;
    
    document.getElementById("pkg-red-count").innerText = 0;
    document.getElementById("pkg-green-count").innerText = 0;
    document.getElementById("pkg-blue-count").innerText = 0;
    document.getElementById("stat-collisions").innerText = 0;
    document.getElementById("stat-collisions-avoided").innerText = 0;
    document.getElementById("stat-energy-saved").innerText = "0.0 Wh";
    
    // Respawns standard fleet
    spawnRobot("AMR-01", 1, 1, "yellow", "#fbbf24");
    spawnRobot("AMR-02", 5, 1, "teal", "#06b6d4");
    spawnRobot("AMR-03", 9, 1, "violet", "#a855f7");
    
    selectedRobotId = robots[0].id;
    updateDiagnosticsPanel();
    updateSystemMetrics();
    
    addLog("SYSTEM", "Simulation parameters reset.");
  });

  document.getElementById("btn-spawn-amr").addEventListener("click", () => {
    let newId = `AMR-${(robots.length + 1).toString().padStart(2, '0')}`;
    let randX = Math.floor(Math.random() * (GRID_SIZE - 2)) + 1;
    let randY = Math.floor(Math.random() * 3) + 1; // spawn on upper aisles
    
    // ensure no obstacle
    while (placedObstacles[randY][randX] || gridLayout[randY][randX] !== 0) {
      randX = Math.floor(Math.random() * (GRID_SIZE - 2)) + 1;
      randY = Math.floor(Math.random() * 3) + 1;
    }
    
    const colors = ["yellow", "teal", "violet", "red", "green"];
    const colorHex = ["#fbbf24", "#06b6d4", "#a855f7", "#ef4444", "#10b981"];
    let idx = robots.length % colors.length;
    
    spawnRobot(newId, randX, randY, colors[idx], colorHex[idx]);
    document.getElementById("active-amrs-count").innerText = robots.length;
  });

  document.getElementById("btn-spawn-pkg").addEventListener("click", () => {
    spawnPackagesOnShelves();
    addLog("SYSTEM", "New orders injected. Packages spawned on inventory pods.");
  });

  // Tools selector
  const toolButtons = document.querySelectorAll(".btn-tool");
  toolButtons.forEach(btn => {
    btn.addEventListener("click", (e) => {
      toolButtons.forEach(b => b.classList.remove("active"));
      btn.classList.add("active");
      currentTool = btn.dataset.tool;
    });
  });

  document.getElementById("tool-clear").addEventListener("click", () => {
    placedObstacles = Array(GRID_SIZE).fill(null).map(() => Array(GRID_SIZE).fill(false));
    placedHumans = [];
    addLog("SYSTEM", "Cleared placed obstacles and pickers.");
  });

  // Slider Weights
  const slider = document.getElementById("utility-slider");
  slider.addEventListener("input", () => {
    let val = slider.value; // 0 to 100
    
    // Derive weights
    w2 = (val / 100) * 0.9;  // Safety weight goes from 0.0 to 0.90
    w1 = 0.90 - w2;          // Speed weight
    w3 = 0.10;               // Energy cost (fixed)
    
    // Update labels
    document.getElementById("weight-speed-val").innerText = `w₁ = ${w1.toFixed(2)}`;
    document.getElementById("weight-safety-val").innerText = `w₂ = ${w2.toFixed(2)}`;
    
    addLog("UTILITY", `Parameters updated: Speed optimize(w₁) = ${w1.toFixed(2)}, Safety optimize(w₂) = ${w2.toFixed(2)}.`);
  });
}

function rebuildAMRListUI() {
  const container = document.getElementById("amr-cards-container");
  container.innerHTML = "";
  
  robots.forEach(r => {
    const card = document.createElement("div");
    card.className = `amr-card ${r.id === selectedRobotId ? 'selected' : ''}`;
    card.addEventListener("click", () => {
      selectedRobotId = r.id;
      // update select styles
      document.querySelectorAll(".amr-card").forEach(c => c.classList.remove("selected"));
      card.classList.add("selected");
      updateDiagnosticsPanel();
    });
    
    let batteryState = r.battery > 50 ? "high" : r.battery > 20 ? "mid" : "low";
    let batColor = r.battery > 50 ? "var(--color-success)" : r.battery > 20 ? "var(--color-warning)" : "var(--color-danger)";
    
    card.innerHTML = `
      <div class="amr-card-info">
        <span class="amr-card-name" style="color:${r.amrColor}">${r.id}</span>
        <span class="amr-card-state">${r.state.replace(/_/g, " ")}</span>
      </div>
      <div class="amr-card-metrics">
        <span class="amr-card-battery" style="color:${batColor}">${Math.round(r.battery)}%</span>
        <span class="battery-indicator">
          <span class="battery-fill" style="width:${r.battery}%; background-color:${batColor}"></span>
        </span>
      </div>
    `;
    container.appendChild(card);
  });
}

function updateDiagnosticsPanel() {
  let r = robots.find(x => x.id === selectedRobotId);
  if (!r) return;
  
  // Re-build active list state labels
  rebuildAMRListUI();
  
  // Update texts
  document.getElementById("active-amr-name").innerText = `${r.id} Live Diagnostics`;
  document.getElementById("diag-status").innerText = r.state.replace(/_/g, " ");
  
  // change status text colors
  let statusEl = document.getElementById("diag-status");
  statusEl.className = "diag-value";
  if (r.state === "CHARGING") statusEl.classList.add("text-blue");
  else if (r.state.startsWith("MOVING")) statusEl.classList.add("text-warning");
  else if (r.state === "SORTING" || r.state === "PICKING") statusEl.classList.add("text-green");
  else statusEl.classList.add("text-muted");
  
  document.getElementById("diag-position").innerText = `Col: ${r.x.toString().padStart(2, '0')} Row: ${r.y.toString().padStart(2, '0')}`;
  document.getElementById("diag-dest").innerText = r.target ? `Col: ${r.target.x.toString().padStart(2, '0')} Row: ${r.target.y.toString().padStart(2, '0')}` : "NONE";
  document.getElementById("diag-task").innerText = r.package ? `SORTING: ${r.package.color.toUpperCase()}` : "ACQUIRING";
  
  // Update diagnostics metrics bars
  document.getElementById("perf-speed-val").innerText = `${r.speed.toFixed(1)} m/s`;
  let speedPct = (r.speed / 2.5) * 100;
  document.getElementById("perf-speed-bar").style.width = `${speedPct}%`;
  
  // Power Draw calculation
  let power = 0;
  if (r.state.startsWith("MOVING")) power = 50 + (r.speed * 40); // 50W base + kinetic speed draw
  if (r.package) power += 30; // 30W lift weight load draw
  if (r.state === "PICKING" || r.state === "SORTING") power = 85;
  if (r.state === "CHARGING") power = 0;
  document.getElementById("perf-power-val").innerText = `${Math.round(power)} Watts`;
  document.getElementById("perf-power-bar").style.width = `${Math.min(100, (power / 150) * 100)}%`;
  
  // Safety Margin text
  let safetyText = "Low Margin (1.0m)";
  let safetyPct = 30;
  if (w2 > 0.6) {
    safetyText = "Ultra High (2.5m)";
    safetyPct = 90;
  } else if (w2 > 0.4) {
    safetyText = "Nominal (1.5m)";
    safetyPct = 60;
  }
  document.getElementById("perf-safety-val").innerText = safetyText;
  document.getElementById("perf-safety-bar").style.width = `${safetyPct}%`;
  
  // Battery bar
  document.getElementById("perf-battery-val").innerText = `${Math.round(r.battery)}%`;
  document.getElementById("perf-battery-bar").style.width = `${r.battery}%`;
  let batColor = r.battery > 50 ? "var(--color-success)" : r.battery > 20 ? "var(--color-warning)" : "var(--color-danger)";
  document.getElementById("perf-battery-bar").style.backgroundColor = batColor;
  
  // Actuators status texts
  document.getElementById("act-wheel-l").innerText = r.leftMotorRPM ? `${r.leftMotorRPM} RPM` : "0 RPM (HOLD)";
  document.getElementById("act-wheel-r").innerText = r.rightMotorRPM ? `${r.rightMotorRPM} RPM` : "0 RPM (HOLD)";
  document.getElementById("act-lift").innerText = r.state === "PICKING" ? `LIFTING (${r.liftSpindleHeight}%)` : r.package ? "ENGAGED (100%)" : "RETRACTED (0%)";
  document.getElementById("act-conveyor").innerText = r.state === "SORTING" ? `TILTING (${r.conveyorAngle.toFixed(1)}°)` : "FLAT (0.0°)";
  
  // Sensors texts
  document.getElementById("camera-text").innerText = r.cameraScan;
  let camEl = document.getElementById("sensor-camera");
  if (r.cameraScan.startsWith("COLOR")) {
    camEl.style.backgroundColor = (r.package.color === "red") ? "rgba(239,68,68,0.2)" : (r.package.color === "green") ? "rgba(16,185,129,0.2)" : "rgba(99,102,241,0.2)";
  } else {
    camEl.style.backgroundColor = "";
  }
  
  document.getElementById("sensor-rfid").innerText = r.rfidRead;
  document.getElementById("sensor-imu").innerText = `PITCH: ${r.imuPitch.toFixed(1)}° ROLL: ${r.imuRoll.toFixed(1)}°`;
}

function updateSystemMetrics() {
  document.getElementById("global-throughput").innerText = `${globalThroughputCount} pkg`;
  
  let totalSorted = globalSortedPackages.red + globalSortedPackages.green + globalSortedPackages.blue;
  let accuracy = totalSorted > 0 ? (totalSorted / (totalSorted + globalMisSorted)) * 100 : 100;
  document.getElementById("global-accuracy").innerText = `${accuracy.toFixed(1)}%`;
  
  document.getElementById("stat-energy-saved").innerText = `${totalEnergySpent.toFixed(2)} Wh`;
}

// Draw LiDAR radar scan in right panel
function drawLidarVisual() {
  const lCanvas = document.getElementById("lidar-canvas");
  const lCtx = lCanvas.getContext("2d");
  const cx = lCanvas.width / 2;
  const cy = lCanvas.height / 2;
  
  lCtx.fillStyle = "#04060b";
  lCtx.fillRect(0, 0, lCanvas.width, lCanvas.height);
  
  // Grid rings
  lCtx.strokeStyle = "rgba(59, 130, 246, 0.15)";
  lCtx.lineWidth = 0.5;
  for (let r = 10; r <= 50; r += 15) {
    lCtx.beginPath();
    lCtx.arc(cx, cy, r, 0, Math.PI*2);
    lCtx.stroke();
  }
  
  // Crosshairs
  lCtx.beginPath();
  lCtx.moveTo(0, cy); lCtx.lineTo(lCanvas.width, cy);
  lCtx.moveTo(cx, 0); lCtx.lineTo(cx, lCanvas.height);
  lCtx.stroke();
  
  let r = robots.find(x => x.id === selectedRobotId);
  if (!r) return;
  
  // Plot 8 direction points
  const angles = [
    -Math.PI / 2,        // N
    -Math.PI / 4,        // NE
    0,                   // E
    Math.PI / 4,         // SE
    Math.PI / 2,         // S
    3 * Math.PI / 4,     // SW
    Math.PI,             // W
    -3 * Math.PI / 4      // NW
  ];
  
  lCtx.strokeStyle = "rgba(16, 185, 129, 0.7)";
  lCtx.lineWidth = 1;
  lCtx.fillStyle = "rgba(16, 185, 129, 0.2)";
  
  lCtx.beginPath();
  for (let i = 0; i < 8; i++) {
    // scale layout: max lidar range = 4.0 meters maps to 50 pixels
    let val = r.lidarReadings[i];
    let len = (val / 4.0) * 50;
    
    let lx = cx + Math.cos(angles[i]) * len;
    let ly = cy + Math.sin(angles[i]) * len;
    
    if (i === 0) lCtx.moveTo(lx, ly);
    else lCtx.lineTo(lx, ly);
    
    // dot point
    lCtx.fillStyle = "var(--color-success)";
    lCtx.fillRect(lx - 2, ly - 2, 4, 4);
  }
  lCtx.closePath();
  lCtx.stroke();
  lCtx.fill();
}

// --- Canvas Interactions ---
function handleCanvasClick(e) {
  let rect = canvas.getBoundingClientRect();
  let mx = e.clientX - rect.left;
  let my = e.clientY - rect.top;
  
  let gridX = Math.floor(mx / TILE_PX);
  let gridY = Math.floor(my / TILE_PX);
  
  // Avoid placing on chargers, bins or shelves
  if (gridLayout[gridY][gridX] !== 0) return;
  
  if (currentTool === "obstacle") {
    placedObstacles[gridY][gridX] = !placedObstacles[gridY][gridX];
    
    // clear human if any
    placedHumans = placedHumans.filter(h => !(h.x === gridX && h.y === gridY));
    
    addLog("USER", `Toggled static obstacle at Grid(${gridX}, ${gridY}).`);
  } 
  else if (currentTool === "human") {
    let existsIdx = placedHumans.findIndex(h => h.x === gridX && h.y === gridY);
    if (existsIdx > -1) {
      placedHumans.splice(existsIdx, 1);
      addLog("USER", `Removed human picker from Grid(${gridX}, ${gridY}).`);
    } else {
      placedHumans.push({
        x: gridX,
        y: gridY,
        dx: 0,
        dy: 0
      });
      // clear obstacle if any
      placedObstacles[gridY][gridX] = false;
      addLog("USER", `Placed human picker at Grid(${gridX}, ${gridY}).`);
    }
  }
}

function handleCanvasDblClick(e) {
  let rect = canvas.getBoundingClientRect();
  let mx = e.clientX - rect.left;
  let my = e.clientY - rect.top;
  
  // Find clicked robot
  robots.forEach(r => {
    let dist = Math.sqrt(Math.pow(r.px - mx, 2) + Math.pow(r.py - my, 2));
    if (dist < 22) {
      selectedRobotId = r.id;
      addLog("SYSTEM", `Diagnostics focus shifted to ${r.id}.`);
    }
  });
}

// Start Simulator
window.onload = init;
