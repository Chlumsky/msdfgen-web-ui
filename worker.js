// Isolate each invocation in a fresh virtual filesystem, reusing compiled code.
async function loadEngine() {
    if (typeof DecompressionStream === 'undefined')
        throw Error('This browser needs gzip DecompressionStream support to load the generator.')
    const bytes = Uint8Array.from(atob('WASM_BASE64'), (c) => c.charCodeAt(0))
    const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))
    return WebAssembly.compile(await new Response(stream).arrayBuffer())
}
let compiled
let packed
function layout({ id, revision, phrase, filename }) {
    const { FS, _layoutText } = packed
    FS.chdir('/')
    FS.writeFile('/text', phrase)
    FS.writeFile('/image', filename)
    _layoutText()
    const script = FS.readFile('/layout.shadron', { encoding: 'utf8' })
    const missing = FS.readFile('/missing', { encoding: 'utf8' }).trim()
    self.postMessage({ id, revision, script, missing })
}
self.onmessage = async ({ data }) => {
    const { args, inputs, outputs, id, stdin, miter } = data
    const log = []
    const print = (line) => log.push(line)
    try {
        if (data.revision != null) return layout(data)
        packed = null
        const module = await (compiled ??= loadEngine())
        const bytes = new TextEncoder().encode(stdin || '')
        let pos = 0
        const engine = await createEngine({
            stdin: () => (pos < bytes.length ? bytes[pos++] : null),
            noInitialRun: true,
            print,
            printErr: print,
            instantiateWasm(imports, receive) {
                const instance = new WebAssembly.Instance(module, imports)
                receive(instance, module)
                return instance.exports
            },
        })
        const { FS, callMain } = engine
        FS.mkdir('/work')
        FS.chdir('/work')
        for (const [name, file] of inputs) FS.writeFile(name, new Uint8Array(await file.arrayBuffer()))
        const atlas = args[0] === '@atlas'
        if (miter) FS.writeFile('/miter', String(miter))
        const metrics =
            !atlas && ['sdf', 'msdf', 'mtsdf', 'psdf'].includes(args[0]) && !args.includes('printvars')
        const runArgs = [...args]
        if (metrics)
            for (const flag of ['-printmetrics', '-estimateerror'])
                if (!args.includes(flag)) runArgs.push(flag)
        const code = callMain(runArgs)
        if (atlas && (FS.analyzePath('/preview').exists || (!code && outputs.length))) packed = engine
        const frame = FS.analyzePath('/frame').exists
            ? FS.readFile('/frame', { encoding: 'utf8' }).split(' ')
            : null
        const files = outputs
            .filter((name) => FS.analyzePath(name).exists)
            .map((name) => [name, new Blob([FS.readFile(name)])])
        const preview = FS.analyzePath('/preview').exists ? FS.readFile('/preview').buffer : null
        if (packed) {
            for (const path of FS.readdir('/work'))
                if (path !== '.' && path !== '..') FS.unlink('/work/' + path)
            if (preview) FS.unlink('/preview')
        }
        self.postMessage({ id, code, files, preview, log, frame, packed: !!packed }, preview ? [preview] : [])
    } catch (error) {
        self.postMessage({ id, revision: data.revision, code: 1, log: [...log, error.message] })
    }
}
