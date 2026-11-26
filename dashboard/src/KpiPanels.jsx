import React from 'react'
import { num, percent, average, fmtMinutes } from './kpiFormat.js'

function KpiPanel({ title, rows }) {
  return (
    <div className="panel kpi-panel">
      <div className="panel-title"><span>{title}</span></div>
      <dl className="kpi-list">
        {rows.map(([label, value, tone]) => (
          <div className="kpi-line" key={label}>
            <dt>{label}</dt>
            <dd className={tone ? 'tone-' + tone : ''}>{value}</dd>
          </div>
        ))}
      </dl>
    </div>
  )
}

const alertIf = (v, tone = 'critical') => (v > 0 ? tone : '')

function fleetRows(state) {
  const robots = state?.robots || []
  const m = state?.metrics || {}
  const online = robots.filter(r => r.online !== false)
  const faulted = online.filter(r => r.state === 'FAULTED' || r.healthy === false)
  const charging = online.filter(r => r.charging)
  const blocked = online.filter(r => r.safety?.path_blocked || r.safety_zone === 'STOP' || r.state?.startsWith('WAITING'))
  const available = online.filter(r => r.state === 'IDLE' && r.healthy !== false && !r.charging)
  return [
    ['Active robots', `${online.length - faulted.length} / ${robots.length}`],
    ['Available', available.length],
    ['Charging', charging.length],
    ['Blocked or waiting', blocked.length, alertIf(blocked.length, 'warning')],
    ['Faulted', faulted.length, alertIf(faulted.length)],
    ['Average battery', num(average(online.map(r => r.battery)), 0, '%')],
    ['Emergency stops', num(m.emergency_stops), alertIf(m.emergency_stops, 'serious')],
  ]
}

function orderRows(m) {
  return [
    ['Total orders', num(m.orders_total)],
    ['Completed', num(m.completed)],
    ['Pending', num(m.pending)],
    ['Processing', num(m.processing)],
    ['Failed', num(m.failed), alertIf(m.failed)],
    ['Late', num(m.late), alertIf(m.late, 'serious')],
    ['Orders / min', num(m.orders_per_minute, 2)],
    ['Average completion', fmtMinutes(m.avg_completion_time, m.completed)],
    ['On time', num(m.on_time_percent, 0, '%')],
  ]
}

function safetyRows(m) {
  return [
    ['Collisions', num(m.collisions), alertIf(m.collisions)],
    ['Near misses', num(m.near_misses_total), alertIf(m.near_misses_total, 'serious')],
    ['Human-distance violations', num(m.human_violations), alertIf(m.human_violations)],
    ['Forklift-distance violations', num(m.forklift_violations), alertIf(m.forklift_violations)],
    ['Minimum robot-robot distance', num(m.min_robot_distance, 2, ' m')],
    ['Minimum forklift distance', num(m.min_forklift_distance, 2, ' m')],
    ['Emergency stops', num(m.emergency_stops), alertIf(m.emergency_stops, 'serious')],
    ['Dynamic replans', num(m.dynamic_replans)],
    ['Obstacle waits', num(m.obstacle_waits)],
  ]
}

function chargingRows(state) {
  const m = state?.metrics || {}
  const robots = (state?.robots || []).filter(r => r.online !== false)
  const chargers = state?.chargers || []
  const used = chargers.filter(c => c.owner).length
  return [
    ['Robots charging', robots.filter(r => r.charging).length],
    ['Average battery', num(average(robots.map(r => r.battery)), 0, '%')],
    ['Charger occupancy', chargers.length ? `${used} / ${chargers.length}` : '—'],
    ['Docking success', percent(m.docking_successes, m.docking_attempts)],
    ['Docking accuracy', num(m.docking_position_error_cm, 1, ' cm')],
    ['Docking angle error', num(m.docking_angle_error_deg, 1, '°')],
    ['Average docking time', num(m.docking_time_s, 1, ' s')],
    ['Energy consumed', num(m.energy_used_wh, 1, ' Wh')],
    ['Energy recovered', num(m.energy_recovered_wh, 1, ' Wh')],
    ['Tasks interrupted to charge', num(m.tasks_interrupted)],
  ]
}

function trafficRows(state) {
  const m = state?.metrics || {}
  const t = state?.traffic || {}
  const all = [...(t.zones || []), ...(t.stations || [])]
  const waiting = new Set(all.flatMap(z => z.queue || []))
  return [
    ['Active reservations', all.filter(z => z.owner).length],
    ['Waiting robots', waiting.size, alertIf(waiting.size, 'warning')],
    ['Reservation conflicts', num(m.reservation_conflicts)],
    ['Deadlocks prevented', num(m.deadlock_preventions)],
    ['Alternative routes', num(m.alternative_routes)],
    ['Intersection waits', num(m.intersection_waits)],
  ]
}

export default function KpiPanels({ state }) {
  const m = state?.metrics || {}
  return (
    <section className="kpi-panels" aria-label="Fleet indicators">
      <KpiPanel title="Fleet health" rows={fleetRows(state)} />
      <KpiPanel title="Orders" rows={orderRows(m)} />
      <KpiPanel title="Safety" rows={safetyRows(m)} />
      <KpiPanel title="Charging" rows={chargingRows(state)} />
      <KpiPanel title="Traffic" rows={trafficRows(state)} />
    </section>
  )
}
