// Run the embedded worker and UI command builder against the shipping binary.
const fs = require('node:fs'),
    vm = require('node:vm'),
    assert = require('node:assert/strict')
const html = fs.readFileSync('index.html', 'utf8')
const source = html.split('<script>')[1].split(/const canvas\s*=/)[0]
const worker = html.split('id="engine">')[1].split('</script>')[0]
const self = {}
const context = {
    self,
    File,
    URL,
    Blob,
    Response,
    DecompressionStream,
    TextDecoder,
    TextEncoder,
    atob,
    console,
    process,
    require,
    __dirname,
    __filename,
    performance,
    setTimeout,
    clearTimeout,
}
vm.createContext(context)
vm.runInContext(source + '\n' + worker + '\nObject.assign(self,{defaults,plan})', context)
const font = process.argv[2]
    ? new File([fs.readFileSync(process.argv[2])], 'Test font.ttf')
    : self.defaults(true).font0
async function test(opts, atlas = false) {
    const s = Object.assign(self.defaults(atlas), { font0: font }, opts)
    const p = self.plan(s)
    let result
    self.postMessage = (data) => (result = data)
    await self.onmessage({ data: { ...p, args: atlas ? ['@atlas', ...p.args] : p.args } })
    const msg = JSON.stringify(p.args) + '\n' + result.log.join('\n')
    assert.equal(result.code, 0, msg)
    assert.equal(result.files.length, p.outputs.length, msg)
    assert.ok(!result.log.some((l) => /Unknown setting/.test(l)), msg)
    for (const [, blob] of result.files) assert.ok(blob.size, msg)
    if (s.type !== 'metrics' && s.imageout) {
        const [w, h, n, lo, hi, bytes] = new Float32Array(result.preview, 0, 6)
        assert.equal(result.preview.byteLength, 24 + w * h * n * bytes, msg)
        assert.ok(w * h > 0, msg)
        console.log(s.type, s.format, w, h, n, lo, hi)
    }
    return result
}
async function main() {
    for (const format of [
        'png',
        'tiff',
        'bmp',
        'text',
        'textfloat',
        'rgba',
        'fl32',
        'bin',
        'binfloat',
        'binfloatbe',
    ])
        await test({ format })
    await test({
        type: 'mtsdf',
        asym: true,
        lower: -6,
        upper: 2,
        testrender: true,
        testrendermulti: true,
        exportshape: true,
        exportsvg: true,
    })
    await test({ type: 'msdf' })
    await test({ source: 'shape', type: 'sdf' })
    await test({ source: 'shape', shapeMode: 'stdin', type: 'psdf', format: 'text', stdout: true })
    await test({
        frame: 'padded',
        pre: 'windingpreprocess',
        fillrule: 'evenodd',
        winding: 'guesswinding',
        angle: '170d',
        seed: '12',
        scanline: 'on',
    })
    await test({ type: 'metrics' })
    await test({ type: 'metrics', metricsFile: true })
    const fitted = await test({ miterlimit: '4' })
    assert.ok(fitted.log.some((line) => line.startsWith('bounds =')))
    assert.ok(fitted.log.some((line) => line.startsWith('SDF error ~ ')))
    const [sx, tx, ty] = fitted.frame
    const explicit = await test({ frame: 'scale', sx, tx, ty })
    assert.deepEqual(Buffer.from(fitted.preview), Buffer.from(explicit.preview))
    if (font) {
        await test({ type: 'msdf' }, true)
        const standard = await test({}, true)
        const [width, height, channels, lo, hi] = new Float32Array(standard.preview, 0, 6)
        assert.equal(channels, 4)
        assert.equal(width, height)
        assert.equal(width % 4, 0)
        assert.equal(hi - lo, 2)
        // The UI uses MTSDF and otherwise follows the native defaults.
        let nativeAtlas
        self.postMessage = (data) => (nativeAtlas = data)
        await self.onmessage({
            data: {
                args: [
                    '@atlas',
                    '-font',
                    font.name,
                    '-type',
                    'mtsdf',
                    '-imageout',
                    'native.png',
                    '-json',
                    'native.json',
                ],
                inputs: [[font.name, font]],
                outputs: ['native.png', 'native.json'],
            },
        })
        assert.equal(nativeAtlas.code, 0)
        assert.deepEqual(Buffer.from(standard.preview), Buffer.from(nativeAtlas.preview))
        if (!process.argv[2]) await test({ source: 'font', char: 'é', axes0: 'wdth=90&wght=650' })
        await test({ source: 'font', type: 'psdf', char: 'A' })
        await test({ source: 'font', char: 'g36', coordinates: 'noemnormalize' })
        await test({ set0: 'charset', list0: new File(['[65, 72]'], 'set.txt'), type: 'softmask' }, true)
        await test({ set0: 'glyphset', list0: new File(['[4, 20]'], 'glyphs.txt'), format: 'tiff' }, true)
        const atlas = await test({ csv: true, arfont: true, shadron: true }, true)
        const layout = async (phrase, filename) => {
            let result
            self.postMessage = (data) => (result = data)
            await self.onmessage({ data: { revision: 1, phrase, filename } })
            return result
        }
        const native = await atlas.files.find(([name]) => name.endsWith('.shadron'))[1].text()
        const live = await layout('Hello, world!', 'atlas.png')
        assert.equal(live.script, native)
        const edited = await layout('AV\nTo①', 'renamed.png')
        assert.equal(edited.missing, '9312')
        assert.ok(edited.script.includes('file("renamed.png")'))
        assert.notEqual(edited.script, live.script)
        const json = JSON.parse(await atlas.files.find(([n]) => n.endsWith('.json'))[1].text())
        assert.ok(json.glyphs.length > 90)
        await test(
            { set0: 'text', text0: '123', packing: 'uniformgrid', cols: 3, outer: '1 2 3 4', type: 'mtsdf' },
            true,
        )
        await test(
            {
                count: 2,
                font1: font,
                scale1: 1,
                set0: 'chars',
                chars0: '[65,70]',
                set1: 'glyphs',
                chars1: '[1,10]',
            },
            true,
        )
        await test({ imageout: false, csv: true }, true)
        await test(
            { bounds: 'dimensions', width: 512, height: 512, sizeMode: 'auto', type: 'hardmask' },
            true,
        )
    }
}
main().catch((e) => {
    console.error(e)
    process.exitCode = 1
})
