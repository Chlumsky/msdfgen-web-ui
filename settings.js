const $ = (id) => document.getElementById(id)
const esc = (value) =>
    String(value ?? '')
        .replaceAll('&', '&amp;')
        .replaceAll('<', '&lt;')
        .replaceAll('>', '&gt;')
        .replaceAll('"', '&quot;')
const sample = new File([`/*sample*/`], 'fox.svg', { type: 'image/svg+xml' })
const sampleUrl = URL.createObjectURL(sample)
const sampleFont = new File([Uint8Array.from(atob('FONT_BASE64'), (c) => c.charCodeAt(0))], 'OpenSans.ttf', {
    type: 'font/ttf',
})
const sampleFontUrl = URL.createObjectURL(sampleFont)
const formats = {
    png: 'PNG',
    bmp: 'BMP',
    tiff: 'TIFF',
    rgba: 'RGBA',
    fl32: 'FL32',
    text: 'Text',
    textfloat: 'Text · float',
    bin: 'Binary',
    binfloat: 'Binary · float',
    binfloatbe: 'Binary · float BE',
}
const types = {
    msdf: 'MSDF · Multi-channel',
    mtsdf: 'MTSDF · Multi-channel + true',
    sdf: 'SDF · True distance',
    psdf: 'PSDF · Perpendicular',
}
const constraints = {
    pots: 'Power of two · square',
    potr: 'Power of two · rectangle',
    square: 'Square',
    square2: 'Square · even',
    square4: 'Square · multiple of 4',
}
const alignment = ['on', 'off', 'horizontal', 'vertical']
const correction = [
    'auto-mixed',
    'auto-fast',
    'auto-full',
    'disabled',
    'distance-fast',
    'distance-full',
    'edge-fast',
    'edge-full',
]
const fontDefaults = (i) => ({ ['set' + i]: 'ascii', ['chars' + i]: '[0x20, 0x7e]', ['scale' + i]: 1 })
const defaultDensity = (atlas) => (atlas ? 3 : 2)
const usesMiters = (s) => ['psdf', 'msdf', 'mtsdf'].includes(s.type) && (s.atlas || s.frame === 'autoframe')
function defaults(atlas) {
    return {
        atlas,
        source: atlas ? 'font' : 'svg',
        svg: sample,
        font0: sampleFont,
        viewBox: [0, 0, 200, 200],
        count: 1,
        ...fontDefaults(0),
        char: 'A',
        coordinates: 'emnormalize',
        type: 'mtsdf',
        width: atlas ? 256 : 64,
        height: atlas ? 256 : 64,
        locked: true,
        frame: 'autoframe',
        sx: 1,
        sy: 1,
        tx: 0,
        ty: 0,
        range: 2,
        units: 'px',
        lower: -1,
        upper: 1,
        format: 'png',
        json: true,
        shape: '{ 0, 0; 100, 0; 50, 100; # }',
        shapeMode: 'defineshape',
        bounds: 'auto',
        sizeMode: 'auto',
        size: 32,
        packing: 'tight',
        origin: 'bottom',
        align: 'default',
        imageout: true,
        cell: 'none',
        cellW: 40,
        cellH: 40,
        uniformorigin: 'vertical',
        padUnit: 'px',
        outerUnit: 'px',
        testW: 512,
        testH: 512,
        phrase: 'Hello, world!',
        isolineDensity: defaultDensity(atlas),
        threads: 0,
        basename: atlas ? 'atlas' : 'output',
    }
}
let single = defaults(false),
    atlas = defaults(true),
    s = atlas
const options = (values, selected) =>
    (Array.isArray(values) ? values.map((v) => [v, v]) : Object.entries(values))
        .map(
            ([v, label]) =>
                `<option value="${esc(v)}" ${v === selected ? 'selected' : ''}>${esc(label)}</option>`,
        )
        .join('')
const helpText = {
    type: 'SDF stores true distance. PSDF preserves sharp tips. MSDF uses three color channels for sharp corners. MTSDF adds true distance in alpha.',
    frame: 'Auto-fit uses the outline bounds. Canvas modes preserve the SVG viewBox. Explicit scales are pixels per shape unit.',
    miterlimit:
        'Limits extra space at sharp corners as a multiple of the outer distance. Use 1 for the ordinary border. Higher values allow longer tips. Single-shape auto-fit resolves this to scale and translation.',
    asym: 'Set signed endpoints separately. Negative distances are outside the outline and positive distances are inside.',
    units: 'Pixels refer to the output bitmap. Shape units follow the input coordinates. One em is the font design size.',
    angle: 'Two edges meeting below this angle form a corner. Enter radians or append d for degrees.',
    seed: 'Changes the initial edge colors without changing geometry.',
    coloringstrategy:
        'Simple alternates colors at corners. Ink trap considers short edges. Distance separates nearby edges and costs more time.',
    errorcorrection:
        'Detect and repair artifacts where the color channels disagree. See CLI help → Error correction for each mode.',
    errordeviationratio:
        'Minimum deviation relative to the distance between texels before a sample is considered an artifact. Default 10/9.',
    errorimproveratio:
        'Minimum ratio of the original error to the corrected error required to accept a correction. Default 10/9.',
    overlap: 'Use the overlap-aware distance calculation when contours intersect.',
    scanline: 'Check the sign against scanline intersections to correct inside and outside classification.',
    pre: 'Resolve intersecting contours before generating the distance field. Winding only adjusts contour orientation.',
    coordinates: 'Use normalized em coordinates or the original design units of the font.',
    edgecolors:
        'Assign cyan, magenta, yellow or white to consecutive edges. Separate contours with commas. Use ? for automatic coloring.',
    align: 'Snap the glyph origin to whole pixels on the selected axes.',
    uniformorigin: 'Align the glyph origins across cells along one or both axes.',
    pad: 'Space inside each glyph box. Enter one value or left, bottom, right and top.',
    outer: 'Extra space outside the glyph box. Enter one value or left, bottom, right and top.',
    shadron: 'Exports a Shadron script using the text above the atlas preview.',
    printmetrics:
        'Include -printmetrics in the native command. View metrics is available for every generated shape.',
    estimateerror:
        'Include -estimateerror in the native command. View metrics always includes the estimated fill error for generated SDFs.',
    sizeMode:
        'Auto fits fixed atlas or cell dimensions, otherwise it starts at 32 pixels per em. Fixed sets the exact size. Minimum allows a larger size.',
    packing: 'Tight packing minimizes unused space. Uniform grid places one glyph in each equal-sized cell.',
}
function help(k) {
    return helpText[k]
        ? ` <span class="tip" tabindex="0" role="button" aria-label="${esc(helpText[k])}">?</span>`
        : ''
}
const select = (k, label, values) =>
    `<label>${label}${help(k)}<select data-k="${k}">${options(values, s[k])}</select></label>`
function field(k, label, placeholder = '', type = 'text', extra = '') {
    return `<label>${label}${help(k)}<input data-k="${k}" type="${type}" value="${esc(s[k])}" placeholder="${esc(placeholder)}" ${extra}></label>`
}
const number = (k, label, min = 1, max = 16384) =>
    field(k, label, 'Auto', 'number', `min="${min}" max="${max}" step="1"`)
const check = (k, label) =>
    `<label class="check"><input data-k="${k}" type="checkbox" ${s[k] ? 'checked' : ''}>${label}${help(k)}</label>`
const row = (...fields) => `<div class="row">${fields.join('')}</div>`
const group = (name, icon, body, action = '') =>
    `<section class="group"><h3>${ico(icon)}${name}${action}</h3>${body}</section>`
const fold = (id, name, icon, body) =>
    `<details id="${id}"><summary>${ico(icon)}${name}</summary>${body}</details>`
const action = (id, name, title = '') => `<button data-action="${id}" title="${title}">${name}</button>`
const area = (k, label) =>
    `<label>${label}${help(k)}<textarea rows="3" data-k="${k}">${esc(s[k])}</textarea></label>`
function drop(k, label, accept) {
    const file = s[k]
    const url = file === sample ? sampleUrl : file === sampleFont ? sampleFontUrl : null
    return `<label class="drop" data-drop="${k}">${ico('upload', 23)}<strong>Drop ${label} here or <span class="accent">browse</span></strong>
    <input type="file" accept="${accept}" aria-label="Choose ${label}" ${s.atlas && k.startsWith('font') ? 'multiple' : ''}></label>
    ${file ? `<div class="row source">${ico('file')}<span>${esc(file.name)}</span>${url ? `<b>Sample</b><a href="${url}" download="${file.name}" title="Save ${file.name}">${ico('download', 15)}</a>` : ''}${action('clear:' + k, ico('x', 15), 'Remove file')}</div>` : ''}`
}
function fontInput(i) {
    const set = s['set' + i]
    return (
        (i ? row('Font ' + (i + 1), action('remove:' + i, 'Remove')) : '') +
        drop('font' + i, 'TTF or OTF', '.ttf,.otf,.ttc,.woff,.woff2') +
        (!s['font' + i] ? action('sampleFont:' + i, 'Use Open Sans') : '') +
        (s.atlas
            ? select('set' + i, 'Character set', {
                  ascii: 'ASCII · printable',
                  text: 'Enter text',
                  chars: 'Unicode ranges',
                  glyphs: 'Glyph indices',
                  charset: 'Character set file',
                  glyphset: 'Glyph set file',
                  allglyphs: 'All glyphs',
              }) +
              (set.endsWith('set')
                  ? drop('list' + i, 'set file', '.txt,.charset')
                  : ['text', 'chars', 'glyphs'].includes(set)
                    ? area(
                          (set === 'text' ? 'text' : 'chars') + i,
                          set === 'text' ? 'Characters' : 'Set syntax · e.g. [32, 126], 160',
                      )
                    : '')
            : field('char', 'Character, code point or glyph index', 'A, 0x41, g36')) +
        fold(
            'fontOptions' + i,
            'Font options',
            'tune',
            field('axes' + i, 'Variation axes', 'wght=600&wdth=90') +
                (s.atlas
                    ? row(field('name' + i, 'Font name'), field('scale' + i, 'Font scale')) +
                      (i === 0 ? check('printvaraxes', 'List variation axes for all fonts') : '')
                    : select('coordinates', 'Coordinates', {
                          emnormalize: 'Normalize to em',
                          noemnormalize: 'Font units',
                      }) + check('printvars', 'List variation axes only')),
        )
    )
}
function sourcePanel() {
    const tabs = s.atlas
        ? ''
        : '<div class="segments">' +
          ['svg', 'font', 'shape']
              .map(
                  (k, i) =>
                      `<button class="${s.source === k ? 'active' : ''}" data-action="source:${k}">${ico(['pen', 'font', 'code'][i], 15)}${['SVG', 'Glyph', 'Shape'][i]}</button>`,
              )
              .join('') +
          '</div>'
    let content
    if (s.source === 'svg')
        content = drop('svg', 'SVG', '.svg') + (!s.svg ? action('sample', 'Use sample fox') : '')
    else if (s.source === 'shape')
        content =
            select('shapeMode', 'Shape description', {
                defineshape: 'Inline definition',
                shapedesc: 'From file',
                stdin: 'Standard input',
            }) +
            (s.shapeMode !== 'shapedesc'
                ? area('shape', 'MSDFgen shape')
                : drop('description', 'shape file', '.txt,.shape'))
    else
        content =
            Array.from({ length: s.count }, (_, i) => fontInput(i)).join('') +
            (s.atlas ? action('add', '+ Add font') : '')
    return group(
        'Input',
        'input',
        tabs + content,
        action('reset', ico('reset', 14) + 'Reset', 'Reset this tool'),
    )
}
function dimensions(x, y) {
    return row(
        number(x, 'Width (px)'),
        x === 'width'
            ? `<button class="link ${s.locked ? 'active' : ''}" data-action="lock" title="Link dimensions" aria-pressed="${s.locked}">${ico('link')}</button>`
            : '',
        number(y, 'Height (px)'),
    )
}
function padding(key, label) {
    return (
        select(key + 'Unit', label + ' units', { px: 'Pixels', em: 'Em' }) +
        field(key, label + ' · one value or L B R T', '0')
    )
}
function rangeControls() {
    function slide(k, label) {
        const span = s.units === 'px' ? 32 : s.atlas ? 1 : 16
        const step = span / 128
        const min = k === 'range' ? step : -span
        return `<label>${label}<div class="range"><input aria-label="${label} slider" type="range" min="${min}" max="${span}" step="${step}" value="${esc(s[k])}" data-slider="${k}"><input type="number" step="any" ${k === 'range' ? 'min="0.000001"' : ''} data-k="${k}" value="${esc(s[k])}"></div></label>`
    }
    return (
        '<div class="range-block">' +
        row(
            select('units', 'Range units', { px: 'Pixels', unit: s.atlas ? 'Em' : 'Shape units' }),
            check('asym', 'Asymmetric'),
        ) +
        (s.asym
            ? slide('lower', 'Outer limit') + slide('upper', 'Inner limit')
            : slide('range', 'Distance range')) +
        '</div>'
    )
}
function framing() {
    const choices = { autoframe: 'Auto-fit shape' }
    if (s.source === 'svg')
        Object.assign(choices, { canvas: 'Fit SVG canvas', padded: 'Fit canvas + outer range' })
    let html = select('frame', 'Framing', { ...choices, scale: 'Uniform scale', ascale: 'Independent X / Y' })
    if (['scale', 'ascale'].includes(s.frame)) {
        html +=
            s.frame === 'scale' ? field('sx', 'Scale') : row(field('sx', 'Scale X'), field('sy', 'Scale Y'))
        html += check('center', 'Center shape')
        if (!s.center) html += row(field('tx', 'Translate X'), field('ty', 'Translate Y'))
    }
    return html
}
function renderSettings() {
    const open = [...document.querySelectorAll('details[open]')].map((d) => d.id)
    const a = s.atlas
    const size = a
        ? row(
              select('sizeMode', 'Glyph size', {
                  auto:
                      s.bounds === 'dimensions' || (s.packing === 'uniformgrid' && s.cell === 'fixed')
                          ? 'Auto · fit to dimensions'
                          : 'Auto · minimum 32 px/em',
                  size: 'Fixed',
                  minsize: 'Minimum',
              }),
              s.sizeMode === 'auto' ? '' : field('size', 'Pixels per em'),
          ) +
          select('bounds', 'Atlas dimensions', {
              auto: s.packing === 'tight' ? 'Auto · square, multiple of 4' : 'Auto · unconstrained',
              ...constraints,
              dimensions: 'Explicit',
          }) +
          (s.bounds === 'dimensions' ? dimensions('width', 'height') : '')
        : dimensions('width', 'height')
    const range = s.type.endsWith('mask') || s.type === 'metrics' ? '' : rangeControls()
    $('settings').innerHTML =
        sourcePanel() +
        group(
            'Distance field',
            'layers',
            select(
                'type',
                'Distance field type',
                a
                    ? { ...types, hardmask: 'Hard mask', softmask: 'Soft mask' }
                    : { ...types, metrics: 'Shape metrics only' },
            ) +
                size +
                range +
                (a ? '' : framing()),
            action('presets', ico('file', 15) + 'Presets', 'Save, load or share settings'),
        ) +
        (a
            ? fold(
                  'layout',
                  'Atlas layout',
                  'grid',
                  select('packing', 'Packing', { tight: 'Tight', uniformgrid: 'Uniform grid' }) +
                      (s.packing === 'uniformgrid'
                          ? number('cols', 'Columns') +
                            select('cell', 'Cell constraint', {
                                none: 'None',
                                ...constraints,
                                fixed: 'Explicit',
                            }) +
                            (s.cell === 'fixed' ? dimensions('cellW', 'cellH') : '') +
                            select('uniformorigin', 'Shared origin', alignment)
                          : '') +
                      select('origin', 'Y origin', ['bottom', 'top']) +
                      select('align', 'Pixel alignment', ['default', ...alignment]) +
                      padding('pad', 'Padding') +
                      padding('outer', 'Outer padding') +
                      check('nokerning', 'Disable kerning'),
              )
            : '') +
        fold(
            'advanced',
            'Advanced settings',
            'tune',
            (usesMiters(s) ? field('miterlimit', 'Miter limit', '1', 'number', 'min="0" step="any"') : '') +
                (a
                    ? ''
                    : select('fillrule', 'Fill rule', [
                          'default',
                          'nonzero',
                          'evenodd',
                          'positive',
                          'negative',
                      ]) +
                      select('winding', 'Contour winding', {
                          default: 'Default',
                          keepwinding: 'Keep',
                          reversewinding: 'Reverse',
                          guesswinding: 'Guess',
                      }) +
                      check('yflip', 'Flip Y')) +
                select('pre', 'Geometry preprocessing', {
                    default: 'Default',
                    preprocess: 'Resolve geometry',
                    nopreprocess: 'Disabled',
                    ...(!a ? { windingpreprocess: 'Winding only' } : {}),
                }) +
                row(
                    select('overlap', 'Overlap', ['default', 'on', 'off']),
                    select('scanline', 'Scanline', ['default', 'on', 'off']),
                ) +
                select('coloringstrategy', 'Edge coloring', ['default', 'simple', 'inktrap', 'distance']) +
                row(field('angle', 'Angle threshold', '3 or 170d'), field('seed', 'Coloring seed', '0')) +
                (!a ? field('edgecolors', 'Edge colors', 'CMY,?,W') : '') +
                select('errorcorrection', 'Error correction', ['default', ...correction]) +
                row(
                    field('errordeviationratio', 'Deviation ratio', '1.111111…'),
                    field('errorimproveratio', 'Improve ratio', '1.111111…'),
                ) +
                (a ? number('threads', 'Native threads · 0 = auto, browser uses 1', 0, 1024) : ''),
        ) +
        fold(
            'exports',
            'Output options',
            'file',
            a
                ? check('imageout', 'Atlas image') +
                      check('json', 'JSON metadata') +
                      check('csv', 'CSV metrics') +
                      check('arfont', 'Artery Font') +
                      check('shadron', 'Shadron preview')
                : (s.type === 'metrics'
                      ? check('metricsFile', 'Save metrics to file')
                      : s.format.startsWith('text')
                        ? check('stdout', 'Write text to standard output')
                        : '') +
                      check('printmetrics', 'Print metrics') +
                      check('estimateerror', 'Estimate error') +
                      check('exportshape', 'Shape description') +
                      check('exportsvg', 'SVG outline') +
                      check('testrender', 'Test render') +
                      check('testrendermulti', 'Multi-channel test render') +
                      (s.testrender || s.testrendermulti ? dimensions('testW', 'testH') : ''),
        )
    for (const id of open) if ($(id)) $(id).open = true
    $('format').innerHTML = options(formats, s.format)
    $('basename').value = s.basename
    $('format').disabled = s.type === 'metrics' || !!(s.source === 'font' && s.printvars)
    $('single').classList.toggle('active', !a)
    $('atlas').classList.toggle('active', a)
}
