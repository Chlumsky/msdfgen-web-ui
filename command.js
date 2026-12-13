// The displayed command and worker invocation share one argument vector.
function plan(s) {
    if (s.source === 'svg' && s.reading && s.reading === s.svg)
        return { args: [], inputs: [], outputs: [], missing: 'Reading SVG…' }
    const a = s.atlas,
        args = a ? [] : [s.type],
        inputs = [],
        outputs = []
    let missing = ''
    function add(flag, ...values) {
        args.push('-' + flag, ...values.map(String))
    }
    function input(file, fallback) {
        if (!file) {
            missing = 'Choose ' + fallback + ' to continue.'
            return fallback
        }
        const name = file.name.replace(/[\\/?]/g, '_')
        if (inputs.some(([n, f]) => n === name && f !== file))
            throw Error('Use distinct filenames for different inputs.')
        inputs.push([name, file])
        return name
    }
    const base = s.basename.trim()
    if (!base || /[\\/:*?"<>|]/.test(base)) throw Error('Enter a valid output name.')
    function out(flag, ext, ...extra) {
        const name = base + ext
        if (inputs.some(([n]) => n === name)) throw Error('Choose an output name different from the input.')
        outputs.push(name)
        add(flag, name, ...extra)
    }
    if (s.source === 'svg') add('svg', input(s.svg, 'input.svg'))
    else if (s.source === 'shape' && s.shapeMode === 'stdin') add('stdin')
    else if (s.source === 'shape')
        add(s.shapeMode, s.shapeMode === 'shapedesc' ? input(s.description, 'shape.txt') : s.shape)
    else
        for (let i = 0; i < s.count; i++) {
            if (i) add('and')
            const file = input(s['font' + i], 'font.ttf'),
                axes = s['axes' + i]?.trim()
            if (!a && s.printvars) {
                add('varfont', file, 'printvars')
                return { args, inputs, outputs, missing }
            }
            const char =
                Array.from(s.char).length === 1 ? s.char.codePointAt(0) : s.char.replace(/^U\+/i, '0x')
            add(
                axes || s.printvaraxes ? 'varfont' : 'font',
                file + (axes ? '?' + axes : ''),
                ...(a ? [] : [char]),
            )
            if (!a) add(s.coordinates)
            else {
                const set = s['set' + i]
                if (set === 'ascii') {
                    if (s.count > 1) add('chars', '[32,126]')
                } else if (set === 'allglyphs') add(set)
                else if (set.endsWith('set')) add(set, input(s['list' + i], 'charset.txt'))
                else if (set === 'text')
                    add('chars', [...new Set(s['text' + i])].map((c) => c.codePointAt(0)).join(', '))
                else add(set, s['chars' + i])
                if (s['name' + i]) add('fontname', s['name' + i])
                if (s.count > 1 || Number(s['scale' + i]) !== 1) add('fontscale', s['scale' + i])
            }
        }
    if (a) {
        add('type', s.type)
        if (s.sizeMode !== 'auto') add(s.sizeMode, s.size)
        if (s.bounds !== 'dimensions' && s.bounds !== 'auto') add(s.bounds)
        if (s.packing === 'uniformgrid') {
            add('uniformgrid')
            if (s.cols) add('uniformcols', s.cols)
            if (s.cell === 'fixed') add('uniformcell', s.cellW, s.cellH)
            else add('uniformcellconstraint', s.cell)
            add('uniformorigin', s.uniformorigin)
        }
        add('yorigin', s.origin)
        if (s.align && s.align !== 'default') add('pxalign', s.align)
        for (const k of ['pad', 'outer'])
            if (s[k]?.trim()) {
                const p = s[k].trim().split(/[ ,]+/)
                if (![1, 4].includes(p.length)) throw Error('Padding requires one value or four values.')
                add(
                    (p.length === 4 ? 'a' : '') + (k === 'outer' ? 'outer' : '') + s[k + 'Unit'] + 'padding',
                    ...p,
                )
            }
        for (const k of ['nokerning', 'printvaraxes']) if (s[k]) add(k)
        if (usesMiters(s) && s.miterlimit !== '' && s.miterlimit != null) add('miterlimit', s.miterlimit)
        if (Number(s.threads)) add('threads', s.threads)
    }
    if (!a || s.bounds === 'dimensions') add('dimensions', s.width, s.height)
    if (!s.type.endsWith('mask') && s.type !== 'metrics') {
        const unit = s.units === 'px' ? 'px' : a ? 'em' : ''
        add((s.asym ? 'a' : '') + unit + 'range', ...(s.asym ? [s.lower, s.upper] : [s.range]))
    }
    if (!a) {
        if (['canvas', 'padded'].includes(s.frame) && s.source === 'svg' && s.svg) {
            const box = s.viewBox
            if (!box) throw Error('This SVG needs a viewBox or dimensions to fit the canvas.')
            const [x, y, w, h] = box
            const border = s.frame === 'padded' ? (s.asym ? -s.lower : s.range / 2) : 0
            const px = s.units === 'px' ? border : 0,
                units = border - px
            const scale = Math.min(
                (s.width - 2 * px) / (w + 2 * units),
                (s.height - 2 * px) / (h + 2 * units),
            )
            if (!(scale > 0 && Number.isFinite(scale))) throw Error('Canvas and range do not fit.')
            add('scale', scale)
            add('translate', (s.width / scale - w) / 2 - x, (s.height / scale - h) / 2 - y)
        } else if (!['scale', 'ascale'].includes(s.frame)) add('autoframe')
        else {
            add(s.frame, s.sx, ...(s.frame === 'ascale' ? [s.sy] : []))
            if (s.center) add('autoframe')
            else add('translate', s.tx, s.ty)
        }
        for (const k of ['yflip', 'estimateerror', 'printmetrics']) if (s[k]) add(k)
    }
    for (const k of ['pre', 'winding']) if (s[k] && s[k] !== 'default') add(s[k])
    for (const k of ['overlap', 'scanline'])
        if (s[k] && s[k] !== 'default') add((s[k] === 'on' ? '' : 'no') + k)
    for (const k of [
        'angle',
        'seed',
        'edgecolors',
        'coloringstrategy',
        'errorcorrection',
        'errordeviationratio',
        'errorimproveratio',
        'fillrule',
    ])
        if (s[k] && s[k] !== 'default') add(k, s[k])
    if (s.type !== 'metrics') {
        add('format', s.format)
        if (!a && s.stdout && s.format.startsWith('text')) add('stdout')
        else if (!a || s.imageout)
            out(
                a ? 'imageout' : 'o',
                '.' +
                    ({ text: 'txt', textfloat: 'txt', binfloat: 'bin', binfloatbe: 'bin' }[s.format] ||
                        s.format),
            )
    } else if (s.metricsFile) out('o', '.txt')
    if (a) {
        for (const k of ['json', 'csv', 'arfont']) if (s[k]) out(k, '.' + k)
        if (s.shadron) out('shadronpreview', '.shadron', s.phrase)
        if (!outputs.length && !s.printvaraxes) throw Error('Select at least one atlas output.')
    } else {
        if (s.exportsvg) out('exportsvg', '.svg')
        if (s.exportshape) out('exportshape', '-shape.txt')
        for (const k of ['testrender', 'testrendermulti'])
            if (s[k]) out(k, '-' + k + '.png', s.testW, s.testH)
    }
    const stdin = s.source === 'shape' && s.shapeMode === 'stdin' ? s.shape : null
    const miter = !a && usesMiters(s) ? Number(s.miterlimit || 1) : 0
    if (!Number.isFinite(miter) || miter < 0) throw Error('Use a nonnegative miter limit.')
    return { args, inputs, outputs, missing, stdin, miter }
}
function quote(arg) {
    return /^[a-zA-Z0-9_./:+,=-]+$/.test(arg) ? arg : "'" + arg.replaceAll("'", "'\\''") + "'"
}
