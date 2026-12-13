// Store only scalar settings. Files, their geometry and the current set of
// font slots belong to the workspace, not to the named preset.
const presetEffects = [
    'stroke',
    'position',
    'join',
    'thickness',
    'shadow',
    'shadowX',
    'shadowY',
    'shadowOpacity',
    'shadowSoftness',
]
const presetKey = () => 'msdfgen.presets.v1.' + (s.atlas ? 'atlas' : 'single')
const fileKey = /^(svg|viewBox|reading|description|font\d+|list\d+|count|atlas)$/
const slotKey = /^(set|axes|name|scale|chars|text)(\d+)$/
function capturePreset() {
    const settings = {}
    for (const [k, v] of Object.entries(s)) {
        if (fileKey.test(k) || !['string', 'number', 'boolean'].includes(typeof v)) continue
        settings[k] = v
    }
    const effects = {}
    for (const id of presetEffects) {
        const el = $(id)
        effects[id] = el.type === 'checkbox' ? el.checked : el.value
    }
    return { settings, effects }
}
function applyPreset({ settings, effects }) {
    // A shared multi-font configuration can have more slots than this page.
    // Leave the additional file pickers empty for the recipient.
    if (s.atlas) while (settings['set' + s.count]) addFont()
    // Keep extra font slots intact if the preset used fewer fonts.
    const keep = (k) => {
        const slot = k.match(slotKey)?.[2]
        return fileKey.test(k) || (slot != null && (Number(slot) >= s.count || !settings['set' + slot]))
    }
    for (const k of Object.keys(s)) if (!keep(k)) delete s[k]
    for (const [k, v] of Object.entries(settings)) {
        if (!keep(k) && k !== '__proto__') s[k] = v
    }
    for (const id of presetEffects) {
        const el = $(id)
        if (el.type === 'checkbox') el.checked = effects[id]
        else el.value = effects[id] ?? el.defaultValue
    }
    $('presets').close()
    update()
}
function openPresets() {
    $('linkPanel').hidden = true
    $('presetTitle').textContent = (s.atlas ? 'Font atlas' : 'Single shape') + ' presets'
    $('presetName').value = ''
    $('presets').showModal()
    editPresets()
}
function editPresets(action, name) {
    const status = $('presetStatus')
    status.textContent = ''
    const list = $('presetList')
    try {
        const key = presetKey()
        const saved = new Map(JSON.parse(localStorage.getItem(key) || '[]'))
        if (action === 'save') {
            if (!name) {
                status.textContent = 'Enter a preset name.'
                return
            }
            if (saved.has(name) && !confirm('Replace “' + name + '” with the current settings?')) return
            saved.set(name, capturePreset())
        } else if (action === 'delete') {
            if (!confirm('Delete “' + name + '”?')) return
            saved.delete(name)
        }
        if (action) {
            $('linkPanel').hidden = true
            localStorage.setItem(key, JSON.stringify([...saved]))
            $('presetName').value = ''
            status.textContent = action === 'save' ? 'Saved “' + name + '”.' : 'Preset deleted.'
        }
        list.replaceChildren()
        for (const [label, preset] of [...saved].sort(([a], [b]) => a.localeCompare(b))) {
            const row = document.createElement('div')
            row.className = 'row'
            row.innerHTML =
                '<span></span><button class="accent">Load</button><button>Bookmark</button><button>Share</button><button>Delete</button>'
            row.children[0].textContent = label
            row.children[1].onclick = () => applyPreset(preset)
            row.children[2].onclick = () => showPresetLink({ preset: label })
            row.children[3].onclick = () => sharePreset(preset)
            row.children[4].onclick = () => editPresets('delete', label)
            list.append(row)
        }
    } catch (error) {
        status.textContent =
            error.name === 'QuotaExceededError'
                ? 'Browser storage is full. Delete another preset and try again.'
                : 'Unable to access presets. Check browser storage permissions.'
    }
}
$('savePreset').onsubmit = (e) => {
    e.preventDefault()
    editPresets('save', $('presetName').value.trim())
}
$('closePresets').onclick = () => $('presets').close()

const tabName = () => (s.atlas ? 'atlas' : 'single')
const maxPresetBytes = 256 * 1024
function showPresetLink(params) {
    const url = new URL(location.href)
    url.hash = ''
    url.search = new URLSearchParams({ mode: tabName(), ...params })
    const offline = params.share && url.protocol === 'file:'
    $('presetURL').value = offline ? url.search : url.href
    $('openPreset').href = url.href
    $('linkHint').textContent = params.share
        ? 'Includes settings, typed text and effects. No files. ' +
          (offline ? 'Append this query to your own HTML file address.' : 'Anyone with the link can read it.')
        : 'Open this link in a new tab and bookmark it in this browser.'
    $('presetStatus').textContent = ''
    $('linkPanel').hidden = false
    $('presetURL').select()
}
$('copyPreset').onclick = async () => {
    const input = $('presetURL')
    try {
        await navigator.clipboard.writeText(input.value)
    } catch {
        input.select()
        if (!document.execCommand('copy')) {
            $('presetStatus').textContent = 'Select and copy the address above.'
            return
        }
    }
    $('presetStatus').textContent = 'Copied.'
}
$('shareCurrent').onclick = () => sharePreset(capturePreset())
async function sharePreset(preset) {
    $('linkPanel').hidden = true
    try {
        const blob = new Blob([JSON.stringify({ version: 1, tab: tabName(), ...preset })])
        if (blob.size > maxPresetBytes) throw Error()
        const stream = blob.stream().pipeThrough(new CompressionStream('gzip'))
        const bytes = new Uint8Array(await new Response(stream).arrayBuffer())
        let binary = ''
        for (const byte of bytes) binary += String.fromCharCode(byte)
        const share = btoa(binary).replaceAll('+', '-').replaceAll('/', '_').replace(/=+$/, '')
        showPresetLink({ share })
    } catch {
        $('presetStatus').textContent = 'Could not compress this preset. Try shortening long text settings.'
    }
}
async function readSharedPreset(encoded) {
    if (encoded.length > 2 * maxPresetBytes || !/^[\w-]+$/.test(encoded)) throw Error()
    const bytes = Uint8Array.from(atob(encoded.replaceAll('-', '+').replaceAll('_', '/')), (c) =>
        c.charCodeAt(0),
    )
    const reader = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip')).getReader()
    const chunks = []
    let length = 0
    while (true) {
        const { value, done } = await reader.read()
        if (done) break
        length += value.length
        if (length > maxPresetBytes) {
            await reader.cancel()
            throw Error()
        }
        chunks.push(value)
    }
    const preset = JSON.parse(await new Blob(chunks).text())
    const { settings, effects } = preset
    if (
        preset.version !== 1 ||
        preset.tab !== tabName() ||
        !effects ||
        !Object.hasOwn(formats, settings.format) ||
        !(
            Object.hasOwn(types, settings.type) ||
            (s.atlas ? ['hardmask', 'softmask'] : ['metrics']).includes(settings.type)
        ) ||
        !(s.atlas ? ['font'] : ['svg', 'shape', 'font']).includes(settings.source)
    )
        throw Error()
    for (const [k, v] of Object.entries(settings)) {
        if (
            !/^[a-zA-Z]\w*$/.test(k) ||
            fileKey.test(k) ||
            Object.hasOwn(Object.prototype, k) ||
            !['boolean', 'number', 'string'].includes(typeof v)
        )
            throw Error()
    }
    for (const k of ['basename', 'char', 'phrase', 'shape', 'set0'])
        if (typeof settings[k] !== 'string') throw Error()
    if (typeof settings.locked !== 'boolean') throw Error()
    for (const id of presetEffects) {
        const el = $(id)
        if (el.type === 'range' && id.startsWith('shadow') && effects[id] === undefined) continue
        if (typeof effects[id] !== (el.type === 'checkbox' ? 'boolean' : 'string')) throw Error()
        if (el.options && ![...el.options].some((o) => o.value === effects[id])) throw Error()
    }
    return preset
}
async function startFromURL() {
    const query = new URLSearchParams(location.search)
    if ((query.get('mode') ?? query.get('tab')) === 'single') s = single
    textView = s.atlas
    if (!query.has('preset') && !query.has('share')) return update()
    document.body.inert = true
    try {
        const preset = query.has('share')
            ? await readSharedPreset(query.get('share'))
            : new Map(JSON.parse(localStorage.getItem(presetKey()) || '[]')).get(query.get('preset'))
        if (!preset) throw Error()
        applyPreset(preset)
    } catch {
        s = s.atlas ? (atlas = defaults(true)) : (single = defaults(false))
        update()
        openPresets()
        $('presetStatus').textContent = query.has('share')
            ? 'Invalid or incompatible shared link. Using defaults.'
            : 'No preset named “' + query.get('preset') + '” is available in this browser for this tool.'
    } finally {
        document.body.inert = false
    }
}
