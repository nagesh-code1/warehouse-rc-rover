import React from 'react'
import { num, DASH, measured } from './format.js'

// The official scoring values of the three problem statements, straight from the metrics node.
function Score({ label, value, tone }) {
  return (
    <div className="score">
      <div className="score-label">{label}</div>
      <div className={`score-value ${tone ? 'tone-' + tone : ''}`}>{value}</div>
    </div>
  )
}

// zero is the goal for these counters; they stay neutral until the metrics node has reported
const zeroGoal = (v) => (!measured(v) ? '' : v > 0 ? 'critical' : 'good')

export default function Scoreboard({ state }) {
  const m = state?.metrics || {}
  const groups = [
    ['2.1 Order fulfilment', [
      ['Orders/min', num(m.orders_per_minute, 2)],
      ['Completed orders', num(m.completed)],
      ['Late orders', num(m.late), measured(m.late) && m.late > 0 ? 'serious' : ''],
      ['Collisions', num(m.collisions), zeroGoal(m.collisions)],
    ]],
    ['2.2 Docking and charging', [
      ['Docking accuracy', num(m.docking_position_error_cm, 1, ' cm')],
      ['Battery-safe tasks', num(m.battery_safe_tasks)],
      ['Charging idle time', num(m.charging_idle_time_s, 0, ' s')],
    ]],
    ['2.3 Humans and moving obstacles', [
      ['Human violations', num(m.human_violations), zeroGoal(m.human_violations)],
      ['Near misses', num(m.near_misses_total), zeroGoal(m.near_misses_total)],
      ['Minimum human distance', num(m.min_human_distance, 2, ' m')],
    ]],
  ]
  return (
    <section className="panel scoreboard" aria-label="Hackathon scoreboard">
      <div className="panel-title">
        <span className="score-title">Hackathon scoreboard</span>
        <span className="muted small">live from the simulation · {DASH} means not measured yet</span>
      </div>
      <div className="score-groups">
        {groups.map(([title, scores]) => (
          <div className="score-group" key={title}>
            <div className="score-group-title">{title}</div>
            <div className="score-row">
              {scores.map(([label, value, tone]) => <Score key={label} label={label} value={value} tone={tone} />)}
            </div>
          </div>
        ))}
      </div>
    </section>
  )
}
