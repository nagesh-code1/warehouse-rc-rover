import React from 'react'
import { clock, robotName, cap } from './format.js'

// One readable sentence per event.  Details written by the nodes are kept, so nothing is invented here.
const SENTENCES = {
  obstacle_detected: (r, d) => `${r} detected ${d || 'a moving obstacle'}`,
  speed_reduced: (r, d) => `${r} reduced speed${d ? ` (${d})` : ''}`,
  obstacle_yield: (r, d) => `${r} stopped to yield${d ? ` to ${d}` : ''}`,
  obstacle_cleared: (r, d) => `${r}: path clear, resuming${d ? ` (${d})` : ''}`,
  dynamic_replan: (r, d) => `${r} replanned around an obstacle${d ? ` (${d})` : ''}`,
  intersection_wait: (r, d) => `${r} is waiting at an intersection${d ? ` (${d})` : ''}`,
  battery_low: (r) => `${r} battery LOW`,
  battery_urgent: (r) => `${r} battery URGENT`,
  battery_critical: (r) => `${r} battery CRITICAL`,
  battery_depleted: (r) => `${r} battery DEPLETED`,
  charge_requested: (r) => `${r} requested a charger`,
  charger_reserved: (r, d) => `${d || 'Charger'} reserved for ${r}`,
  dock_started: (r, d) => `${r} docking${d ? ` (${d})` : ''}`,
  dock_succeeded: (r, d) => `${r} docked successfully${d ? ` (${d})` : ''}`,
  dock_failed: (r, d) => `${r} docking failed${d ? ` (${d})` : ''}`,
  charge_started: (r) => `${r} charging started`,
  charge_finished: (r) => `${r} charging finished`,
  undocked: (r) => `${r} undocked and rejoined the fleet`,
  task_interrupted: (r, d) => `${r} interrupted its task to charge${d ? ` (${d})` : ''}`,
  task_continue: (r, d) => `${r} will finish its order before charging${d ? ` (${d})` : ''}`,
  battery_safe_task: (r, d) => `${r} completed a battery-safe task${d ? ` (${d})` : ''}`,
  human_violation: (r, d) => `${r} violated the human safety distance${d ? ` (${d})` : ''}`,
  forklift_violation: (r, d) => `${r} violated the forklift safety distance${d ? ` (${d})` : ''}`,
  near_miss_human: (r, d) => `${r} near miss with a worker${d ? ` (${d})` : ''}`,
  near_miss_forklift: (r, d) => `${r} near miss with the forklift${d ? ` (${d})` : ''}`,
}

export function eventSentence(e) {
  const make = SENTENCES[e.category]
  if (make) return make(robotName(e.robot) || 'Fleet', e.detail)
  return cap(e.detail || e.category.replaceAll('_', ' '))
}

const SEV_ICON = { info: 'ℹ', warn: '⚠', error: '✖' }

export default function EventFeed({ state }) {
  const events = [...(state?.events || [])].reverse().slice(0, 60)
  return (
    <div className="panel">
      <div className="panel-title"><span>Live event feed</span><span className="muted small">newest first</span></div>
      <ol className="feed" aria-live="polite">
        {events.length === 0 && <li className="muted">no events yet</li>}
        {events.map(e => (
          <li key={e.seq} className={`feed-line sev-${e.severity}`}>
            <time className="mono">[{clock(e.wall)}]</time>
            <span className="ev-ic" aria-hidden>{SEV_ICON[e.severity] || 'ℹ'}</span>
            <span>{eventSentence(e)}</span>
          </li>
        ))}
      </ol>
    </div>
  )
}
