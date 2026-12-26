export const normalize = (p) => { const o = []; for (const s of p.split('/')) if (s === '..') o.pop(); else if (s && s !== '.') o.push(s); return '/' + o.join('/'); };
export const join = (...a) => normalize(a.join('/'));
export const basename = (p) => p.split('/').pop();
export const extname = (p) => (basename(p).match(/.(\.[^.]*)$/) ?? ['', ''])[1];
