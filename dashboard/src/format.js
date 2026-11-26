// Display helpers.  The backend reports -1 (or nothing) for a value that has not been measured yet: it is shown as a
// dash, never as zero.
export const DASH = '—'

export const measured = (v) => typeof v === 'number' && Number.isFinite(v) && v >= 0

export const num = (v, digits = 0, unit = '') => (measured(v) ? `${v.toFixed(digits)}${unit}` : DASH)

export const percent = (part, whole) => (measured(part) && whole > 0 ? `${((100 * part) / whole).toFixed(0)}%` : DASH)

export const average = (values) => {
  const ok = values.filter(measured)
  return ok.length ? ok.reduce((a, b) => a + b, 0) / ok.length : null
}

export const clock = (wall) => (measured(wall) ? new Date(wall * 1000).toLocaleTimeString([], { hour12: false }) : DASH)

export const robotName = (id) => (id ? id.replace(/^robot/, 'Robot ') : '')

export const cap = (text) => (text ? text.charAt(0).toUpperCase() + text.slice(1) : '')
