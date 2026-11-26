import React from 'react'
import { ROBOT_COLOR, ROBOT_SHORT, STATUS } from './theme.js'
import { measured } from './format.js'

// Extra layers of the live map.  Workers and the forklift are drawn from the simulator (evaluation view); the tracks,
// arrows and rings are what each robot itself measured with its LiDAR.
const fy = (y) => -y
const PREDICT_S = 2.0            // arrow length: where the tracker expects the obstacle in this many seconds
const ZONE_COLOR = { WARNING: STATUS.warning, CAUTION: STATUS.serious, STOP: STATUS.critical }

export function ChargerLayer({ layout, chargers }) {
  const live = Object.fromEntries((chargers || []).map(c => [c.id, c]))
  return (layout.chargers || []).map(c => {
    const s = live[c.id] || {}
    const col = s.owner ? ROBOT_COLOR[s.owner] || '#8bb8f2' : '#8bb8f2'
    const label = s.charging_robot ? `⚡ ${ROBOT_SHORT[s.charging_robot] || s.charging_robot} ${Math.round(s.battery ?? 0)}%`
      : s.owner ? `reserved ${ROBOT_SHORT[s.owner] || s.owner}` : 'free'
    return (
      <g key={c.id}>
        <rect x={c.x - c.width / 2} y={fy(c.y1)} width={c.width} height={c.y1 - c.y0}
          fill={s.charging_robot ? col : '#1d3350'} stroke={col} strokeWidth="0.06" rx="0.04" />
        <circle cx={c.dock[0]} cy={fy(c.dock[1])} r="0.1" fill="none" stroke={col} strokeWidth="0.03" strokeDasharray="0.06 0.05" />
        <text x={c.x} y={fy(c.y0) + 0.3} className="map-charger" textAnchor="middle">{c.id} · {label}{s.queue?.length > 0 ? ` · ⏳ ${s.queue.map(q => ROBOT_SHORT[q] || q).join(' ')}` : ''}</text>
      </g>
    )
  })
}

function Worker({ a }) {
  return (
    <g transform={`translate(${a.x} ${fy(a.y)})`}>
      <title>{a.name}</title>
      <circle r="0.26" fill="#f2c14e" stroke="#0d0d0d" strokeWidth="0.04" />
      <circle cy="-0.07" r="0.08" fill="#0d0d0d" />
      <path d="M-0.13 0.14 Q0 -0.03 0.13 0.14" fill="#0d0d0d" />
      <text y="-0.34" className="map-actor" textAnchor="middle">{a.name}</text>
    </g>
  )
}

function Forklift({ a }) {
  return (
    <g transform={`translate(${a.x} ${fy(a.y)})`}>
      <title>{a.name}</title>
      <g transform={`rotate(${-(a.yaw * 180) / Math.PI})`}>
        <rect x="-0.55" y="-0.4" width="0.85" height="0.8" rx="0.06" fill="#f07f13" stroke="#0d0d0d" strokeWidth="0.05" />
        <rect x="-0.3" y="-0.25" width="0.4" height="0.5" fill="#0d0d0d" opacity="0.65" />
        <rect x="0.3" y="-0.3" width="0.5" height="0.09" fill="#d7d7d2" />
        <rect x="0.3" y="0.21" width="0.5" height="0.09" fill="#d7d7d2" />
      </g>
      <text y="-0.6" className="map-actor" textAnchor="middle">{a.name}</text>
    </g>
  )
}

export function ActorLayer({ actors }) {
  return (actors || []).map(a => (a.kind === 'forklift' ? <Forklift key={a.name} a={a} /> : <Worker key={a.name} a={a} />))
}

export function TrackLayer({ robots }) {
  return robots.flatMap(r => (r.safety?.tracks || []).map(t => {
    const col = ROBOT_COLOR[r.id] || '#898781'
    const tipX = t.x + t.vx * PREDICT_S
    const tipY = t.y + t.vy * PREDICT_S
    return (
      <g key={`${r.id}-${t.id}`} opacity={Math.max(0.35, t.confidence)}>
        <circle cx={t.x} cy={fy(t.y)} r={Math.max(0.15, t.width / 2)} fill="none" stroke={col} strokeWidth="0.04" />
        <line x1={t.x} y1={fy(t.y)} x2={tipX} y2={fy(tipY)} stroke={col} strokeWidth="0.05" markerEnd="url(#track-arrow)" />
      </g>
    )
  }))
}

// Ring through the nearest obstacle the robot measured, in the colour of the safety zone it is in.
export function SafetyRings({ robots }) {
  return robots.map(r => {
    const col = ZONE_COLOR[r.safety_zone]
    const d = r.nearest_obstacle_distance
    if (!col || !measured(d)) return null
    return <circle key={r.id} cx={r.x} cy={fy(r.y)} r={d} fill={col} fillOpacity="0.07" stroke={col} strokeWidth="0.04" strokeDasharray="0.16 0.1" />
  })
}

// A path a robot reports as blocked, and reservations held by a faulted robot.
export function BlockedLayer({ robots, layout, zones }) {
  const areas = [...layout.zones, ...(layout.cross_cells || [])]
  const faulted = new Set(robots.filter(r => r.state === 'FAULTED').map(r => r.id))
  const closed = areas.filter(a => faulted.has(zones[a.id]?.owner))
  const blocks = robots.filter(r => r.safety?.path_blocked).flatMap(r => {
    const near = [...(r.safety.tracks || [])].sort((a, b) => Math.hypot(a.x - r.x, a.y - r.y) - Math.hypot(b.x - r.x, b.y - r.y))[0]
    return near ? [{ key: r.id, x: near.x, y: near.y }] : []
  })
  return (
    <g>
      {closed.map(a => <rect key={a.id} x={a.x0} y={fy(a.y1)} width={a.x1 - a.x0} height={a.y1 - a.y0} fill="url(#blocked-hatch)" stroke={STATUS.critical} strokeWidth="0.05" />)}
      {blocks.map(b => (
        <g key={b.key}>
          <circle cx={b.x} cy={fy(b.y)} r="0.55" fill="url(#blocked-hatch)" stroke={STATUS.critical} strokeWidth="0.05" />
          <text x={b.x} y={fy(b.y) - 0.85} className="map-flag crit" textAnchor="middle">BLOCKED</text>
        </g>
      ))}
    </g>
  )
}

export function MapDefs() {
  return (
    <defs>
      <marker id="track-arrow" markerWidth="5" markerHeight="5" refX="4" refY="2.5" orient="auto"><path d="M0 0 L5 2.5 L0 5 Z" fill="#f0efec" /></marker>
      <pattern id="blocked-hatch" width="0.3" height="0.3" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
        <rect width="0.12" height="0.3" fill={STATUS.critical} opacity="0.4" />
      </pattern>
    </defs>
  )
}
