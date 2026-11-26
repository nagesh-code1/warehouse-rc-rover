import { DASH, measured, num, percent, average } from './format.js'
import { fmtTime } from './theme.js'

export { num, percent, average }

// the average completion time means nothing before the first delivery
export const fmtMinutes = (seconds, completed) => (measured(seconds) && completed > 0 ? fmtTime(seconds) : DASH)
