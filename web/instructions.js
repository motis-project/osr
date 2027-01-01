const lower = t => t[0].toLowerCase() + t.slice(1);
const ordinal = n => n + (['th', 'st', 'nd', 'rd'][n % 100 > 10 && n % 100 < 14 ? 0 : n % 10] || 'th');
export const formatDistance = d => {
    if (d >= 975) return `${(d / 1000).toFixed(1)} km`;
    return `${d >= 100 ? Math.round(d / 50) * 50 : Math.max(10, Math.round(d / 10) * 10)} m`;
};

const printStreet = s => s.split(/\s*;\s*/).join(' / ');

const getNames = p => [p.street, p.road_number]
    .flatMap(x => (x || '').split(';'))
    .map(x => x.trim())
    .filter(x => x);

const getLanes = lanes => {
    if (!lanes) return null;
    const n = lanes.length, valid = [...lanes.keys()].filter(k => lanes[k].is_valid);
    const first = valid[0], last = valid[valid.length - 1], k = valid.length;
    if (k === n || last - first + 1 !== k) return null;
    const number = ['', '', 'two ', 'three ', 'four ', 'five '][k] ?? `${k} `;
    const lane = k === 1 ? 'lane' : 'lanes';
    if (first === 0) return `the ${number}left ${lane}`;
    if (last === n - 1) return `the ${number}right ${lane}`;
    if (first === n - 1 - last) return `the ${number}middle ${lane}`;
    const fromLeft = first <= n - 1 - last;
    const words = (fromLeft ? valid : valid.map(x => n - 1 - x).reverse())
        .map(x => ['first', 'second', 'third', 'fourth', 'fifth'][x] ?? ordinal(x + 1));
    return `the ${words.join(' and ')} ${lane} from the ${fromLeft ? 'left' : 'right'}`;
};

const getLaneText = (i, text) => {
    const lanes = getLanes(i.lanes);
    if (!lanes || !text || i.type.endsWith('roundabout')) return null;
    const what = i.type === 'stay' && text.includes(' to stay on ')
        ? text.slice(text.indexOf('stay on '))
        : text.replace(' to stay on ', ' and stay on ').replace(/^(Take the exit) on the (left|right)/, '$1');
    return `Use ${lanes} to ${lower(what)}`;
};

const getText = (i, exit, currentNames) => {
    const common = i.names.filter(x => currentNames.includes(x));
    const isSame = common.length !== 0;
    const onto = i.street && !isSame ? ` onto ${printStreet(i.street)}` : '';
    const ontoOrStay = isSame ? ` to stay on ${common[0]}` : onto;
    const dir = (i.direction || '').replace('slight_', 'slightly ').replace('sharp_', 'sharp ');
    const vertical = i.vertical_direction ? ` ${i.vertical_direction}` : '';
    switch (i.type) {
        case 'turn': return i.direction === 'turn_around' ? 'Make a U-turn' : `Turn ${dir}${ontoOrStay}`;
        case 'continue': return onto ? `Continue${onto}` : null;
        case 'stay': return `Keep ${dir}${ontoOrStay}`;
        case 'ramp_on': return i.street ? `Merge onto ${printStreet(i.street)}` : `Merge ${dir}`;
        case 'ramp_off': return `Take the exit on the ${dir}${i.street ? ` to ${printStreet(i.street)}` : ''}`;
        case 'enter_roundabout': {
            if (!exit) return 'Enter the roundabout';
            const isNew = exit.street && !currentNames.includes(exit.street);
            return `At the roundabout, take the ${ordinal(exit.exit)} exit${isNew ? ` onto ${printStreet(exit.street)}` : ''}`;
        }
        case 'exit_roundabout': return `Leave the roundabout at the ${ordinal(i.exit)} exit${onto}`;
        case 'stairs': return `Take the stairs${vertical}`;
        case 'elevator': {
            const n = ['', 'one', 'two', 'three', 'four', 'five'][i.floors] ?? i.floors;
            return `Take the elevator${vertical}${i.floors ? ` ${n} floor${i.floors === 1 ? '' : 's'}` : ''}`;
        }
        case 'crossing': return `Cross ${printStreet(i.street)}`;
        case 'destination': return 'You have reached your destination';
        default: return null;
    }
};

const getJunctions = segments => {
    const out = [];
    let pos = 0, lastPos = 0, names = [], isExitPrinted = false, isOnRamp = false;
    segments.forEach((f, idx) => {
        pos += f.properties.distance;
        const instruction = f.properties.instruction;
        if (instruction.type === 'none') return;
        const following = segments.slice(idx + 1).map(x => x.properties);
        const to = following.find(x => x.street && x.street === instruction.street);
        const i = {...instruction, names: getNames(to || instruction)};
        const c = f.geometry.coordinates;
        const told = out.slice(-1)
            .flatMap(x => x.text.split(/ onto | to stay on | to /).slice(1))
            .flatMap(x => x.split(' / '));
        const known = [getCommonStreets(segments, lastPos, pos), getNames(f.properties)].find(x => x.length !== 0);
        if (!isOnRamp && known) names = [...known, ...told];
        lastPos = pos;
        if (i.type === 'exit_roundabout' && isExitPrinted) {
            isExitPrinted = false;
            if (i.names.length !== 0) names = i.names;
            out[out.length - 1].end = pos;
            return;
        }
        let exit = null;
        if (i.type === 'enter_roundabout') {
            const next = following.map(x => x.instruction).find(x => x.type !== 'none');
            exit = next && next.type === 'exit_roundabout' ? next : null;
            isExitPrinted = exit !== null;
        }
        const prev = out[out.length - 1];
        if (i.type === 'continue' && i.street && prev && prev.raw && pos - prev.end <= 50) {
            prev.raw = {...prev.raw, street: i.street, names: i.names};
            prev.text = getText(prev.raw, null, prev.names);
            prev.laneText = getLaneText(prev.raw, prev.text);
            names = i.names;
            return;
        }
        const text = getText(i, exit, names);
        const before = names;
        isOnRamp = i.type === 'ramp_off' || (isOnRamp && i.type === 'stay');
        if (isOnRamp) names = [];
        else if (i.type !== 'crossing' && i.names.length !== 0) names = i.names;
        if (text) out.push({
            text, laneText: getLaneText(i, text), type: i.type,
            pos, end: pos, at: c[c.length - 1], names: before,
            raw: ['turn', 'stay', 'ramp_on', 'ramp_off'].includes(i.type) && i.direction !== 'turn_around' ? i : null
        });
    });
    return out;
};

const getSpeakTime = text => text.length / 15;

export const getAnnouncements = (segments, profile) => {
    const isCar = profile === 'car', isBike = profile.startsWith('bike'), isFoot = !isCar && !isBike;
    const minLong = isCar ? 2000 : isBike ? 800 : 400;
    const after = isCar ? 50 : isBike ? 25 : 10;
    const out = getJunctions(segments);
    for (let k = out.length - 1; k >= 0; --k) {
        const a = out[k], next = out[k + 1], prev = out[k - 1];
        const from = prev ? prev.end : 0;
        const isDestination = a.type === 'destination';
        const getMeters = seconds => getDistanceBefore(segments, a.pos, seconds);
        const spoken = (text, lead) => ({
            text, lead, pos: a.pos - lead, end: a.pos, at: positionAt(segments, a.pos - lead), junction: a.at
        });
        a.gap = a.pos - from;
        a.sentence = isDestination ? 'you will reach your destination' : lower(a.laneText || a.text);
        a.plain = isDestination ? a.sentence : lower(a.text);

        let nowTime = 0;
        if (isDestination) {
            if (isFoot) a.now = spoken(a.text, 0);
        } else {
            const isNextClose = next && (isFoot ? next.gap <= 15 : !next.early);
            const then = isNextClose ? [`, then ${next.sentence}`, `, then ${next.plain}`] : [''];
            const texts = then.flatMap(t => [a.text + t, a.text.split(/ onto | to stay on /)[0] + t]);
            const text = texts.find(t => isFoot ? !next || getSpeakTime(t) <= next.gap : getMeters(getSpeakTime(t)) <= a.gap);
            const shortest = texts[texts.length - 1];
            if (text || then[0] || !prev) {
                nowTime = getSpeakTime(text || shortest) + 3;
                a.now = spoken(text || shortest, isFoot ? 0 : Math.min(a.gap, Math.max(10, getMeters(nowTime))));
            }
        }

        for (const sentence of isFoot ? [] : new Set([a.sentence, a.plain])) {
            const minTime = getSpeakTime(`In 500 m, ${sentence}`) + 1 + nowTime;
            const early = Math.max(100, Math.ceil(getMeters(Math.max(15, minTime)) / 100) * 100);
            const lead = Math.min(early, a.gap - (prev ? Math.min(after, a.gap / 2) : 0));
            if (!a.early && lead >= Math.max(50, getMeters(minTime))) {
                a.early = spoken(`In ${formatDistance(lead)}, ${sentence}`, lead);
            }
        }

        if (prev && a.gap >= minLong) {
            const [name, length] = getLongestStreet(segments, from, a.pos);
            const isNamed = length >= 0.8 * a.gap;
            const d = formatDistance((isNamed ? length : a.gap) - after);
            prev.after = {
                text: isNamed ? `Stay on ${name} for ${d}` : `Follow the road for ${d}`,
                pos: from + after, at: positionAt(segments, from + after), junction: positionAt(segments, from),
                where: `${formatDistance(after)} after the junction`
            };
        }
    }
    return out;
};

const getDistanceBefore = (segments, target, seconds) => {
    let pos = 0, distance = 0;
    const before = [];
    for (const f of segments) {
        if (pos >= target) break;
        before.push(f.properties);
        pos += f.properties.distance;
    }
    for (const p of before.reverse()) {
        if (p.cost >= seconds) return distance + p.distance * seconds / p.cost;
        distance += p.distance;
        seconds -= p.cost;
    }
    return distance;
};

const getCommonStreets = (segments, from, to) => {
    let common = null, pos = 0;
    for (const f of segments) {
        if (pos >= from && pos < to && f.properties.distance > 0) {
            const names = getNames(f.properties);
            common = common === null ? names : common.filter(x => names.includes(x));
        }
        pos += f.properties.distance;
    }
    return common || [];
};

const getLongestStreet = (segments, from, to) => {
    let names = null, pos = 0, length = 0;
    for (const f of segments) {
        const x = getNames(f.properties);
        if (pos >= from && pos < to && x.length !== 0) {
            const next = names === null ? x : names.filter(n => x.includes(n));
            if (next.length === 0) break;
            names = next;
            length = pos + f.properties.distance - from;
        }
        pos += f.properties.distance;
    }
    return [(names || [])[0], length];
};

const positionAt = (segments, target) => {
    let pos = 0;
    for (const f of segments) {
        const d = f.properties.distance;
        if (pos + d >= target && d > 0) {
            const c = f.geometry.coordinates.map(x => new maplibregl.LngLat(x[0], x[1]));
            const total = c.slice(1).reduce((sum, x, k) => sum + c[k].distanceTo(x), 0);
            let rest = (target - pos) / d * total;
            for (let k = 1; k < c.length; ++k) {
                const l = c[k - 1].distanceTo(c[k]);
                if (rest <= l && l > 0) {
                    const r = Math.max(0, rest / l);
                    return [c[k - 1].lng + r * (c[k].lng - c[k - 1].lng), c[k - 1].lat + r * (c[k].lat - c[k - 1].lat)];
                }
                rest -= l;
            }
            return c[c.length - 1].toArray();
        }
        pos += d;
    }
    return segments[0].geometry.coordinates[0];
};
