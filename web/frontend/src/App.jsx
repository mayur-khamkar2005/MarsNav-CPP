import { useState, useEffect } from 'react';
import { Target, Navigation, Map as MapIcon, Battery, Crosshair, AlertTriangle } from 'lucide-react';

function App() {
  const [data, setData] = useState(null);

  useEffect(() => {
    window.updateMarsData = (newData) => {
      setData(newData);
    };
    
    const poll = () => {
      const script = document.createElement('script');
      // Load data.js from the same directory (web/)
      script.src = `./data.js?t=${Date.now()}`;
      script.onload = () => script.remove();
      script.onerror = () => script.remove();
      document.body.appendChild(script);
    };
    
    const interval = setInterval(poll, 150);
    poll();
    return () => clearInterval(interval);
  }, []);

  if (!data) return (
    <div className="flex h-screen items-center justify-center text-accent-blue animate-pulse text-2xl font-bold tracking-widest uppercase">
      Initializing Telemetry...
    </div>
  );

  const cellSize = 32;
  const mapWidth = data.map.width;
  const mapHeight = data.map.height;

  const terrainColors = {
    0: { fill: '#a8b1ba', stroke: '#2b3540' }, // Flat
    1: { fill: '#dcb85e', stroke: '#ad8d43' }, // Sand
    2: { fill: '#bd7b44', stroke: '#8f5a34' }, // Slope
    3: { fill: '#313944', stroke: '#66707b' }, // Obstacle
    4: { fill: '#4fd37d', stroke: '#b7f8c8' }, // Solar
  };

  const stateColors = {
    IDLE: 'text-gray-400',
    SCANNING: 'text-accent-yellow',
    MOVING: 'text-accent-blue',
    RECHARGING: 'text-accent-green',
    EMERGENCY: 'text-accent-red'
  };

  return (
    <div className="min-h-screen p-6 max-w-[1600px] mx-auto flex flex-col gap-6">
      <header className="flex flex-col md:flex-row justify-between items-start md:items-end gap-4">
        <div>
          <div className="text-mars-500 text-xs tracking-[0.2em] uppercase mb-1 font-bold flex items-center gap-2">
            <Target size={14} /> Mission Control
          </div>
          <h1 className="text-3xl md:text-4xl font-extrabold tracking-tight bg-clip-text text-transparent bg-gradient-to-r from-white to-gray-400">
            Autonomous Mars Rover
          </h1>
        </div>
        <div className="flex gap-3">
          <div className="glass px-4 py-2 rounded-full text-sm text-gray-300 flex items-center gap-2">
            <Navigation size={16} className="text-accent-blue" />
            Planner <span className="text-white font-bold">Risk-Aware A*</span>
          </div>
          <div className="glass px-4 py-2 rounded-full text-sm text-gray-300 flex items-center gap-2">
            <MapIcon size={16} className="text-accent-green" />
            Path <span className="text-white font-bold">Smoothed</span>
          </div>
        </div>
      </header>

      {/* Metrics Grid */}
      <div className="grid grid-cols-2 md:grid-cols-3 lg:grid-cols-6 gap-4">
        <MetricCard label="Mission Time" value={`${data.time.toFixed(1)}s`} sub="Simulation Clock" />
        <MetricCard label="Rover State" value={data.state} sub={data.commandPending ? "Latency Pending" : "Delivered"} valueClass={stateColors[data.state] || 'text-white'} />
        <MetricCard label="Coordinate" value={`${data.position.x.toFixed(1)}, ${data.position.y.toFixed(1)}`} sub="Continuous Pose" />
        <MetricCard label="Grid Cell" value={`${data.gridPosition.x}, ${data.gridPosition.y}`} sub="Current Map Index" />
        
        <div className="glass p-4 rounded-xl flex flex-col justify-between shadow-[inset_0_1px_0_rgba(255,255,255,0.05)]">
          <div className="flex justify-between items-center text-gray-400 font-semibold text-xs uppercase tracking-widest">
            <span>Battery</span>
            {data.battery < 20 ? <AlertTriangle size={14} className="text-accent-red animate-pulse" /> : <Battery size={14} className="text-accent-green" />}
          </div>
          <div className="text-2xl font-bold mt-2 text-white">{data.battery.toFixed(1)}%</div>
          <div className="w-full h-2 bg-mars-600 rounded-full mt-3 overflow-hidden">
            <div className="h-full bg-gradient-to-r from-accent-red via-accent-yellow to-accent-green transition-all duration-300" style={{ width: `${data.battery}%` }}></div>
          </div>
        </div>

        <MetricCard label="Range" value={data.distanceToTarget.toFixed(1)} sub="Cells to Target" />
      </div>

      <div className="grid grid-cols-1 lg:grid-cols-4 gap-6 flex-1">
        {/* Map Area */}
        <div className="lg:col-span-3 glass rounded-2xl overflow-hidden flex flex-col glow border border-gray-800">
          <div className="px-5 py-3 border-b border-gray-800 flex justify-between items-center bg-mars-800/50">
            <h2 className="font-bold text-gray-200 flex items-center gap-2">
              <Crosshair size={18} className="text-accent-blue" /> Terrain Operations Map
            </h2>
            <div className="text-xs text-gray-400">{data.map.width} x {data.map.height} grid | {data.visibilityPercent.toFixed(1)}% revealed</div>
          </div>
          
          <div className="flex-1 relative overflow-hidden bg-mars-900 cursor-crosshair">
            <div className="scan-line"></div>
            <svg viewBox={`0 0 ${mapWidth * cellSize} ${mapHeight * cellSize}`} style={{ width: '100%', height: 'auto' }} className="drop-shadow-2xl">
              <rect width={mapWidth * cellSize} height={mapHeight * cellSize} fill="#080d12" rx="8" />

              {/* Known Cells */}
              {data.map.cells.map(([x, y, terrain]) => {
                const t = terrainColors[terrain] || terrainColors[0];
                return (
                  <rect key={`${x}-${y}`} x={x * cellSize} y={y * cellSize} width={cellSize - 1} height={cellSize - 1} rx="4" fill={t.fill} stroke={t.stroke} strokeWidth="1" className="transition-all duration-500" />
                );
              })}

              {/* Space Decor */}
              <circle cx={mapWidth * cellSize * 0.12} cy={mapHeight * cellSize * 0.16} r="40" fill="#cf8c4a" opacity="0.6"/>
              <circle cx={mapWidth * cellSize * 0.8} cy={mapHeight * cellSize * 0.8} r="60" fill="#58a6ff" opacity="0.2"/>

              {/* Planned Path */}
              {data.path && data.path.length > 0 && (
                <polyline
                  points={data.path.map(p => `${(p[0] + 0.5) * cellSize},${(p[1] + 0.5) * cellSize}`).join(' ')}
                  fill="none" stroke="#58a6ff" strokeWidth="4" strokeLinecap="round" strokeLinejoin="round" strokeDasharray="10 6" className="opacity-90"
                  style={{ animation: 'dash 2s linear infinite' }}
                />
              )}

              {/* Lidar Rays */}
              {data.lidar.map((ray, i) => {
                const cx = (data.position.x + 0.5) * cellSize;
                const cy = (data.position.y + 0.5) * cellSize;
                const ex = cx + Math.cos(ray[0]) * ray[1] * cellSize;
                const ey = cy + Math.sin(ray[0]) * ray[1] * cellSize;
                return (
                  <line key={`lidar-${i}`} x1={cx} y1={cy} x2={ex} y2={ey} stroke={ray[2] == 1 ? "#ff6b8a" : "#f5c542"} strokeWidth={ray[2] == 1 ? "2" : "1.5"} opacity="0.6" strokeLinecap="round" />
                );
              })}

              {/* Target Marker */}
              <g 
                transform={`translate(${data.target.x * cellSize + cellSize / 2}, ${data.target.y * cellSize + cellSize / 2})`}
                style={{ transition: 'transform 0.3s cubic-bezier(0.4, 0, 0.2, 1)' }}
              >
                <circle r={cellSize * 0.4} fill="#ff6b8a" stroke="#fff" strokeWidth="2" className="animate-pulse" />
                <circle r={cellSize * 0.2} fill="#9b1f42" />
              </g>

              {/* Rover */}
              <g transform={`translate(${(data.position.x + 0.5) * cellSize}, ${(data.position.y + 0.5) * cellSize})`} style={{ transition: 'transform 0.3s cubic-bezier(0.4, 0, 0.2, 1)' }}>
                <circle r={cellSize * 0.6} fill="none" stroke="#4fd37d" strokeWidth="2" className="animate-pulse-ring transform-origin-center" />
                <circle r={cellSize * 0.35} fill="#4fd37d" stroke="#fff" strokeWidth="2" className="drop-shadow-[0_0_8px_rgba(79,211,125,0.8)]" />
                <polygon points="-4,-4 4,0 -4,4" fill="#111" transform="rotate(0) translate(2,0)" />
              </g>
            </svg>
          </div>
        </div>

        {/* Sidebar */}
        <div className="flex flex-col gap-4">
          <SidebarSection title="Mission Status">
            <Row label="Target" value={`${data.target.x}, ${data.target.y}`} />
            <Row label="Command" value={data.commandPending ? "Latency Pending" : "Delivered"} />
            <Row label="ETA" value={`${data.eta.toFixed(1)}s`} />
            <Row label="Route Nodes" value={data.pathNodes} />
          </SidebarSection>
          
          <SidebarSection title="Sensor Stack">
            <Row label="Lidar Min" value={`${data.lidarMin.toFixed(2)} m`} />
            <Row label="Lidar Hits" value={data.lidarHits} />
            <Row label="Tilt" value={`${data.tilt.toFixed(1)} deg`} />
          </SidebarSection>

          <SidebarSection title="Map Intelligence">
            <ProgressBar label="Visible" value={data.visibleCells} max={data.map.width * data.map.height} color="bg-accent-blue" />
            <ProgressBar label="Obstacles" value={data.visibleObstacles} max={data.visibleCells || 1} color="bg-accent-red" />
            <ProgressBar label="Solar" value={data.visibleSolarZones} max={data.visibleCells || 1} color="bg-accent-green" />
          </SidebarSection>

          <SidebarSection title="Legend">
            <div className="grid grid-cols-2 gap-y-2 text-sm text-gray-300 mt-2">
              <LegendItem color="#a8b1ba" label="Flat" />
              <LegendItem color="#dcb85e" label="Sand" />
              <LegendItem color="#bd7b44" label="Slope" />
              <LegendItem color="#313944" label="Obstacle" />
              <LegendItem color="#4fd37d" label="Solar" />
              <LegendItem color="#080d12" label="Fog" />
              <LegendItem color="#58a6ff" label="Path" isLine />
              <LegendItem color="#7ee787" label="Rover" isCircle />
            </div>
          </SidebarSection>
        </div>
      </div>
    </div>
  );
}

function MetricCard({ label, value, sub, valueClass = "text-white" }) {
  return (
    <div className="glass p-4 rounded-xl flex flex-col justify-between shadow-[inset_0_1px_0_rgba(255,255,255,0.05)]">
      <div className="text-xs uppercase tracking-widest text-gray-400 font-semibold">{label}</div>
      <div className={`text-2xl font-bold mt-2 ${valueClass}`}>{value}</div>
      <div className="text-xs text-gray-500 mt-1">{sub}</div>
    </div>
  );
}

function SidebarSection({ title, children }) {
  return (
    <div className="glass p-5 rounded-xl border border-gray-800">
      <h2 className="text-sm tracking-widest uppercase text-gray-400 font-bold mb-4">{title}</h2>
      <div className="flex flex-col gap-3">
        {children}
      </div>
    </div>
  );
}

function Row({ label, value }) {
  return (
    <div className="flex justify-between items-center text-sm border-b border-gray-800/50 pb-2 last:border-0 last:pb-0">
      <span className="text-gray-400">{label}</span>
      <strong className="text-gray-200">{value}</strong>
    </div>
  );
}

function ProgressBar({ label, value, max, color }) {
  const pct = Math.min(100, Math.max(0, (value / max) * 100)) || 0;
  return (
    <div className="flex items-center gap-3 text-sm">
      <span className="text-gray-400 w-16">{label}</span>
      <div className="flex-1 h-2 bg-mars-700 rounded-full overflow-hidden">
        <div className={`h-full ${color}`} style={{ width: `${pct}%` }}></div>
      </div>
      <strong className="text-gray-200 w-8 text-right">{value}</strong>
    </div>
  );
}

function LegendItem({ color, label, isLine, isCircle }) {
  return (
    <div className="flex items-center gap-2">
      {isLine ? (
        <div className="w-4 h-1 rounded-full" style={{ backgroundColor: color }}></div>
      ) : isCircle ? (
        <div className="w-3 h-3 rounded-full border-2 border-white" style={{ backgroundColor: color }}></div>
      ) : (
        <div className="w-4 h-4 rounded" style={{ backgroundColor: color, border: '1px solid rgba(255,255,255,0.2)' }}></div>
      )}
      <span>{label}</span>
    </div>
  );
}

export default App;
