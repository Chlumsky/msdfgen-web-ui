// Optional browser regression tests. Run with playwright-core and Chrome installed.
const { chromium } = require('playwright-core')
const assert = require('node:assert/strict')
const { pathToFileURL } = require('node:url')
const path = require('node:path')

async function test(page) {
    const errors = []
    page.on('pageerror', (error) => errors.push(String(error)))
    page.on('console', (message) => {
        if (message.type() === 'error' || message.text().includes('WebGL: INVALID'))
            errors.push(message.text())
    })
    await page.addInitScript(() => {
        window.jobs = []
        window.disposed = 0
        window.Worker = class extends window.Worker {
            postMessage(data, ...rest) {
                if (data.args) window.jobs.push(data.args)
                super.postMessage(data, ...rest)
            }
            terminate() {
                window.disposed++
                super.terminate()
            }
        }
    })
    await page.goto(pathToFileURL(path.join(__dirname, 'index.html')).href)
    const done = () =>
        page.waitForFunction(
            () => !busy && image && (!textView || layoutData) && document.querySelector('#log.done'),
        )
    await done()
    assert.deepEqual(await page.locator('#modes button').allTextContents(), [
        'Raw',
        'Resolved',
        'Isolines',
        'Rendered',
    ])
    assert.equal(await page.textContent('#modes .active'), 'Rendered')
    await page.click('#modes button:text("Resolved")')
    assert.equal(await page.evaluate(() => mode), 2)
    await page.click('#modes button:text("Rendered")')
    await testPerspective(page)
    assert.deepEqual(await page.evaluate(() => [s.type, image.n, $('channel').selectedIndex]), [
        'mtsdf',
        4,
        0,
    ])
    assert.equal(await page.locator('#advanced [data-k=miterlimit]').count(), 1)
    await testIsolines(page, '3')
    assert.equal(await page.getAttribute('.coffee', 'href'), 'https://buymeacoffee.com/chlumsky')
    const drag = await page
        .locator('#files a')
        .first()
        .evaluate(async (link) => {
            const dataTransfer = new DataTransfer()
            dataTransfer.setData('text/uri-list', link.href)
            link.dispatchEvent(new DragEvent('dragstart', { dataTransfer }))
            const [file] = dataTransfer.files
            const original = await (await fetch(link.href)).arrayBuffer()
            const bytes = new Uint8Array(await file.arrayBuffer())
            return [
                file.name,
                file.type,
                dataTransfer.getData('text/uri-list'),
                dataTransfer.getData('DownloadURL').startsWith('image/png:atlas.png:'),
                bytes.length === original.byteLength &&
                    new Uint8Array(original).every((v, i) => bytes[i] === v),
            ]
        })
    assert.deepEqual(drag, ['atlas.png', 'image/png', '', true, true])
    assert.equal(await page.locator('#typeset.active').count(), 1)
    assert.equal(await page.locator('#atlas.active').count(), 1)
    // Dispatch the edits in the same event loop turn to guarantee that the
    // worker's first response has not yet been processed, even on a fast CPU.
    await page.evaluate(() => {
        window.change = (name, v) => {
            const el = document.querySelector('[data-k="' + name + '"]')
            el.value = v
            el.dispatchEvent(new Event('input', { bubbles: true }))
        }
        change('type', 'msdf')
        run()
        if (!busy) throw Error('Missing active job')
        change('range', '5')
        change('type', 'psdf')
        change('range', '9')
        change('type', 'sdf')
        change('range', '6')
        change('basename', 'fresh')
        $('phrase').value = 'final'
        $('phrase').dispatchEvent(new Event('input'))
    })
    await done()
    assert.deepEqual(
        await page.evaluate(() => [
            jobs.length,
            disposed,
            image.n,
            image.hi - image.lo,
            layoutData.quads.length,
        ]),
        [3, 0, 1, 6, 5],
    )
    assert.equal(await page.locator('a[download="fresh.png"]').count(), 1)
    const metadata = await page
        .locator('a[download="fresh.json"]')
        .evaluate(async (a) => (await (await fetch(a.href)).json()).atlas)
    assert.equal(metadata.type, 'sdf')
    assert.equal(metadata.distanceRange, 6)
    await page.uncheck('#auto')
    await page.fill('[data-k=range]', '8')
    await page.waitForTimeout(400)
    assert.equal(await page.locator('#files a').count(), 0)
    assert.equal(await page.evaluate(() => jobs.length), 3)
    await page.click('#generate')
    await done()
    assert.equal(await page.evaluate(() => image.hi - image.lo), 8)
    await page.click('#single')
    await page.waitForTimeout(350)
    assert.equal(await page.evaluate(() => jobs.length), 4)
    await page.check('#auto')
    await done()
    assert.equal(await page.evaluate(() => image.w), 64)
    await testIsolines(page, '2')
    await page.evaluate(() => {
        change('range', 4)
        run()
        $('generate').click()
    })
    assert.equal(await page.isChecked('#auto'), false)
    await page.check('#auto')
    await done()
    await page.setInputFiles('[data-drop=svg] input', path.join(__dirname, 'sample.svg'))
    await done()
    assert.match(await page.locator('#command').textContent(), /sample\.svg/)
    await page.click('[data-action="source:font"]')
    await done()
    await page.fill('[data-k=char]', '一')
    await page.waitForSelector('#log.error')
    assert.match(await page.textContent('#empty'), /no glyph for U\+4E00/)
    assert.equal(await page.locator('#files a').count(), 0)
    assert.equal(await page.evaluate(() => image), null)
    await page.fill('[data-k=char]', 'A')
    await done()
    await page.click('#metrics')
    assert.match(await page.textContent('pre'), /SDF error ~ /)
    await page.click('#close')
    assert.doesNotMatch(await page.textContent('#command'), /-estimateerror/)
    const count = await page.evaluate(() => jobs.length)
    await page.evaluate(() => document.querySelector('[data-k=estimateerror]').click())
    assert.match(await page.textContent('#command'), /-estimateerror/)
    await page.waitForTimeout(300)
    assert.equal(await page.evaluate(() => jobs.length), count)
    await page.selectOption('[data-k=type]', 'mtsdf')
    await done()
    assert.equal(await page.locator('#advanced [data-k=miterlimit]').count(), 1)
    await testEffects(page)
    await page.click('#atlas')
    await done()
    assert.equal(await page.evaluate(() => textView), true)
    await page.click('[data-action=presets]')
    await page.fill('#presetName', 'Atlas <test>')
    await page.click('#savePreset button')
    await page.waitForSelector('#presetList span')
    await page.click('#presetList button:text("Bookmark")')
    const bookmark = await page.inputValue('#presetURL')
    assert.equal(new URL(bookmark).searchParams.get('mode'), 'atlas')
    assert.equal(new URL(bookmark).searchParams.get('preset'), 'Atlas <test>')
    await page.click('#presetList button:text("Share")')
    await page.waitForSelector('#linkPanel:not([hidden])')
    const query = await page.inputValue('#presetURL')
    assert.match(query, /^\?mode=atlas&share=[\w-]+$/)
    const fresh = await page.context().browser().newPage()
    await fresh.goto(new URL(query, page.url()).href)
    await fresh.waitForSelector('#log.done')
    assert.deepEqual(
        await fresh.evaluate(() => [s.type, $('stroke').checked, $('shadow').checked, localStorage.length]),
        ['mtsdf', true, true, 0],
    )
    await fresh.goto(page.url() + '?mode=single')
    await fresh.waitForSelector('#log.done')
    assert.equal(await fresh.locator('#single.active').count(), 1)
    await fresh.goto(page.url() + '?mode=single&share=broken')
    await fresh.waitForSelector('#presets[open]')
    assert.match(await fresh.textContent('#presetStatus'), /Invalid/)
    await fresh.close()
    await page.goto(bookmark)
    await done()
    assert.equal(await page.evaluate(() => s.type), 'mtsdf')
    await page.goto(bookmark.split('?')[0])
    await page.reload()
    await done()
    await page.setInputFiles('[data-drop=font0] input', {
        name: 'other.ttf',
        mimeType: 'font/ttf',
        buffer: require('node:fs').readFileSync(path.join(__dirname, 'OpenSans.ttf')),
    })
    await done()
    await page.click('[data-action=presets]')
    assert.equal(await page.textContent('#presetList span'), 'Atlas <test>')
    await page.click('#presetList button:text("Load")')
    await done()
    assert.deepEqual(
        await page.evaluate(() => [
            s.font0.name,
            s.type,
            $('stroke').checked,
            $('join').value,
            $('position').value,
            $('shadow').checked,
        ]),
        ['other.ttf', 'mtsdf', true, 'Rounded', 'Inner', true],
    )
    await page.click('[data-action=presets]')
    page.once('dialog', (d) => d.accept())
    await page.click('#presetList button:text("Delete")')
    assert.equal(await page.locator('#presetList span').count(), 0)
    await page.click('#closePresets')
    await testCoverage(page)
    await testShadow(page)
    await testPixelGrid(page)
    assert.deepEqual(errors, [])
}
async function testIsolines(page, initial) {
    const url = await page.locator('#files a').first().getAttribute('href')
    assert.ok(!(await page.isVisible('#isolineControl')))
    await page.click('#modes button:text("Isolines")')
    assert.equal(await page.inputValue('#isolineDensity'), initial)
    const snapshot = () =>
        page.evaluate(() => {
            draw()
            return canvas.toDataURL()
        })
    await page.locator('#isolineDensity').press('Home')
    const sparse = await snapshot()
    await page.locator('#isolineDensity').press('End')
    const color = await snapshot()
    assert.ok(sparse !== color)
    assert.ok(!(await page.isVisible('#isolineStyle')))
    await page.selectOption('#isolineStyle', 'classic', { force: true })
    assert.ok(color !== (await snapshot()))
    await page.selectOption('#isolineStyle', 'color', { force: true })
    await page.evaluate((value) => {
        $('isolineDensity').value = value
        $('isolineDensity').dispatchEvent(new Event('input'))
        zoom = 40 / (textView ? layoutData.unit : 1)
        draw()
    }, initial)
    assert.equal(await page.locator('#gridPlane.texels').count(), initial === '2' ? 1 : 0)
    if (initial === '3') {
        await page.click('#sheet')
        await page.evaluate(() => {
            zoom = 40
            draw()
        })
        assert.ok(await page.isVisible('#gridPlane.texels'))
        await page.click('#typeset')
    }
    await page.click('#fit')
    await page.click('#modes button:text("Rendered")')
    assert.ok(!(await page.isVisible('#isolineControl')))
    assert.equal(await page.locator('#files a').first().getAttribute('href'), url)
}
async function testPixelGrid(page) {
    const samples = await page.evaluate(() => {
        textView = false
        dx = 3
        dy = -5
        const ctx = gridPlane.getContext('2d')
        const alpha = (x, y) =>
            ctx.getImageData(
                Math.floor(gridPlane.width / 2 + dx + x),
                Math.floor(gridPlane.height / 2 + dy + y),
                1,
                1,
            ).data[3]
        const results = []
        for (const width of [9, 10]) {
            const data = new Float32Array(6 + width * width)
            data.set([width, width, 1, -1, 1, 4])
            setImage(data.buffer)
            for (const scale of [16, 22.62, 22.63, 24, 31.99, 32, 48]) {
                zoom = scale
                draw()
                // Texel (4,4) exists on both the coarse and fine grids.
                const center = (4.5 - width / 2) * scale
                results.push({
                    front: gridPlane.classList.contains('texels'),
                    scale,
                    dot: alpha(center, center),
                    inside: alpha(center + scale / 2, center + scale / 2),
                    adjacent: alpha(center + scale, center),
                })
            }
        }
        return results
    })
    for (const sample of samples) {
        assert.equal(sample.front, sample.scale >= 22.63)
        assert.ok(sample.dot > 80)
        assert.equal(sample.inside, 0)
        assert.equal(sample.adjacent > 80, sample.front)
    }
    const contrast = await page.evaluate(() => {
        $('modes').children[0].click()
        const data = new Float32Array(6 + 9 * 9)
        data.set([9, 9, 1, -1, 1, 4])
        const sample = (value) => {
            data.fill(value, 6)
            setImage(data.buffer)
            const x = Math.floor(canvas.width / 2 + dx),
                y = Math.floor(canvas.height / 2 + dy + 12)
            const pixels = new Uint8Array(4 * 13)
            if (gl) gl.readPixels(x, canvas.height - 1 - y, 13, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixels)
            else pixels.set(canvas.getContext('2d').getImageData(x, y, 13, 1).data)
            return [pixels[0], pixels[48], pixels[3]]
        }
        const black = sample(0),
            white = sample(1)
        $('modes').querySelector('[data-mode="1"]').click()
        return { black, white, empty: sample(0) }
    })
    assert.ok(contrast.black[0] > 20 && contrast.black[1] === 0)
    assert.ok(contrast.white[0] < 235 && contrast.white[1] === 255)
    assert.equal(contrast.empty[2], 0)
}
async function testPerspective(page, modifier = 'Control') {
    const snapshot = () =>
        page.evaluate(() => {
            draw()
            return canvas.toDataURL()
        })
    const flat = await snapshot()
    const box = await page.locator('#canvas').boundingBox()
    const x = Math.floor(box.x + box.width / 2),
        y = Math.floor(box.y + box.height / 2)
    await page.mouse.move(x, y)
    if (modifier === 'Meta') {
        await page.keyboard.down('Control')
        assert.ok(!(await page.isVisible('#pivot')))
        await page.mouse.down()
        await page.mouse.move(x + 20, y + 10)
        await page.mouse.up()
        await page.keyboard.up('Control')
        assert.ok(await page.evaluate(() => !yaw && !tilt && dx && dy))
        await page.evaluate(() => fit())
        await page.mouse.move(x, y)
    }
    await page.keyboard.down(modifier)
    const pivot = await page.locator('#pivot').boundingBox()
    assert.ok(Math.abs(pivot.x + pivot.width / 2 - box.x - box.width / 2) < 1)
    assert.ok(Math.abs(pivot.y + pivot.height / 2 - box.y - box.height / 2) < 1)
    await page.mouse.down()
    await page.mouse.move(x + 100, y)
    assert.ok(
        await page.evaluate(() => {
            const camera = cameraFor(stage.clientWidth, stage.clientHeight)
            const left = unproject(-60, 0, camera),
                right = unproject(60, 0, camera)
            return yaw < 0 && tilt === 0 && left.y === 0 && right.y === 0 && Math.abs(left.x) < right.x
        }),
    )
    await page.keyboard.up(modifier)
    assert.ok(!(await page.isVisible('#pivot')))
    await page.mouse.move(x + 55, y - 105, { steps: 4 })
    await page.mouse.up()
    assert.ok(await page.isVisible('#level'))
    await page.keyboard.down(modifier)
    await page.evaluate(() => window.dispatchEvent(new Event('blur')))
    assert.ok(!(await page.isVisible('#pivot')))
    await page.keyboard.up(modifier)
    assert.ok(
        await page.evaluate(() => {
            const camera = cameraFor(stage.clientWidth, stage.clientHeight)
            // With tilt first, the horizontal centerline stays horizontal under yaw.
            return (
                yaw < 0 &&
                tilt > 0 &&
                !dx &&
                !dy &&
                unproject(60, 0, camera).y === 0 &&
                unproject(0, 60, camera).x < 0
            )
        }),
    )
    assert.ok(flat !== (await snapshot()))
    const angles = await page.evaluate(() => [yaw, tilt])
    await page.mouse.move(x, y)
    await page.mouse.down()
    await page.mouse.move(x + 20, y + 16)
    await page.mouse.up()
    assert.deepEqual(await page.evaluate(() => [yaw, tilt]), angles)
    assert.ok(await page.evaluate(() => dx !== 0 && dy !== 0))
    const anchor = () =>
        page.evaluate(() => {
            const point = unproject(20, 16, cameraFor(stage.clientWidth, stage.clientHeight))
            return [(point.x - dx) / scaleFactor(), (point.y - dy) / scaleFactor()]
        })
    const before = await anchor()
    await page.evaluate(() => magnify(1.5, 20, 16))
    const after = await anchor()
    assert.ok(after.every((v, i) => Math.abs(v - before[i]) < 1e-6))
    // The projected center of the artwork stays on a grid intersection.
    const dotAlpha = await page.evaluate(() => {
        const { width: w, height: h } = gridPlane
        const { cx, cy, skew, depthX, depthY } = cameraFor(w, h)
        const d = 1 - depthX * dx - depthY * dy
        const x = Math.floor(w / 2 + (cx * dx - skew * dy) / d)
        const y = Math.floor(h / 2 + (cy * dy) / d)
        return gridPlane.getContext('2d').getImageData(x, y, 1, 1).data[3]
    })
    assert.ok(dotAlpha > 80)
    const tilted = await snapshot()
    await page.click('#grid')
    assert.ok(!(await page.isVisible('#gridPlane')))
    assert.ok(tilted === (await snapshot()))
    await page.click('#grid')
    assert.ok(await page.isVisible('#gridPlane'))
    await page.click('#level')
    assert.ok(await page.evaluate(() => !yaw && !tilt && zoom > 0))
    await page.mouse.dblclick(x, y)
    assert.ok(flat === (await snapshot()))
}
async function testShadow(page) {
    const values = await page.evaluate(() => {
        // Empty RGB and a vertical edge only in alpha. The shadow must
        // follow alpha even when the foreground displays only RGB.
        $('channel').selectedIndex = 0
        $('shadow').checked = true
        $('shadowOpacity').value = '60'
        $('shadowX').value = '1'
        $('shadowY').value = '0'
        $('shadowSoftness').value = '2'
        const data = new Float32Array(6 + 64 * 4)
        data.set([8, 8, 4, -2, 2, 4])
        for (let i = 0; i < 64; i++) data[6 + 4 * i + 3] = Math.max(0, Math.min(1, 0.5 + ((i % 8) - 3.5) / 4))
        setImage(data.buffer)
        function sample() {
            draw()
            const x = Math.floor(canvas.width / 2),
                y = Math.floor(canvas.height / 2)
            const pixels = new Uint8Array(9 * 4)
            if (gl) gl.readPixels(x, y, 9, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixels)
            else pixels.set(canvas.getContext('2d').getImageData(x, y, 9, 1).data)
            return [pixels[3], pixels[11], pixels[19], pixels[35]]
        }
        const soft = sample()
        $('shadowSoftness').value = '1'
        const sharp = sample()
        $('shadowOpacity').value = '0'
        return [soft, sharp, sample()]
    })
    for (const [i, expected] of [
        [0, [0, 24, 77, 153]],
        [1, [0, 0, 77, 153]],
        [2, [0, 0, 0, 0]],
    ])
        assert.ok(
            expected.every((v, k) => Math.abs(values[i][k] - v) <= 1),
            JSON.stringify(values),
        )
}
async function testCoverage(page) {
    const alpha = await page.evaluate(() => {
        $('stroke').checked = $('shadow').checked = false
        textView = false
        zoom = 4
        // A straight edge centered on a pixel, encoded in a two-texel range.
        const data = new Float32Array(6 + 64)
        data.set([8, 8, 1, -1, 1, 4])
        for (let i = 0; i < 64; i++) data[i + 6] = Math.max(0, Math.min(1, 0.5 + ((i % 8) - 3.5) / 2))
        setImage(data.buffer)
        const mid = Math.floor(canvas.width / 2)
        dx = mid + 0.5 - canvas.width / 2
        draw()
        const pixels = new Uint8Array(12)
        if (gl) gl.readPixels(mid - 1, Math.floor(canvas.height / 2), 3, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixels)
        else
            pixels.set(
                canvas.getContext('2d').getImageData(mid - 1, Math.floor(canvas.height / 2), 3, 1).data,
            )
        return [pixels[3], pixels[7], pixels[11], screenRange(2, 0.2, 0.2)]
    })
    assert.ok(alpha[1] === 127 || alpha[1] === 128, 'Expected 50% coverage, got ' + alpha[1] + '/255')
    assert.deepEqual([alpha[0], alpha[2], alpha[3]], [0, 255, 1])
    // At 60° the center scales are 4 and 2 px/texel. The same 1/16-texel
    // distance therefore yields 50% + 3/16 coverage, rather than 75%.
    const tilted = await page.evaluate(() => {
        dx -= 0.25
        rotateView(0, Math.PI / 3)
        const x = Math.floor(canvas.width / 2),
            y = Math.floor(canvas.height / 2)
        const pixel = new Uint8Array(4)
        if (gl) gl.readPixels(x, canvas.height - 1 - y, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixel)
        else pixel.set(canvas.getContext('2d').getImageData(x, y, 1, 1).data)
        dx += 0.25
        rotateView(0, 0)
        return pixel[3]
    })
    assert.ok(Math.abs(tilted - 175) <= 2, 'Unexpected perspective coverage ' + tilted)
}
async function testEffects(page) {
    const snapshot = () =>
        page.evaluate(() => {
            draw()
            return canvas.toDataURL()
        })
    const url = await page.locator('#files a').first().getAttribute('href')
    const plain = await snapshot()
    await page.click('#effectsToggle')
    await page.check('#stroke')
    const outer = await snapshot()
    await page.locator('#thickness').press('End')
    const slider = await page.locator('#thickness').boundingBox()
    assert.ok(await page.isVisible('#strokeWarning'))
    await page.locator('#thickness').press('Home')
    assert.deepEqual(await page.locator('#thickness').boundingBox(), slider)
    assert.ok(!(await page.isVisible('#strokeWarning')))
    await page.evaluate(() => {
        $('thickness').value = '.45'
        $('thickness').dispatchEvent(new Event('input', { bubbles: true }))
    })
    await page.selectOption('#join', 'Rounded')
    const rounded = await snapshot()
    await page.selectOption('#position', 'Center')
    const center = await snapshot()
    await page.selectOption('#position', 'Inner')
    const inner = await snapshot()
    assert.equal(new Set([plain, outer, rounded, center, inner]).size, 5)
    await page.check('#shadow')
    assert.ok(await page.isVisible('#shadowOptions'))
    assert.equal(await page.locator('#canvas').evaluate((el) => getComputedStyle(el).filter), 'none')
    const darkShadow = await snapshot()
    assert.ok(darkShadow !== inner)
    await page.locator('#shadowY').press('ArrowRight')
    assert.ok((await snapshot()) !== darkShadow)
    await page.click('#background')
    assert.deepEqual(await page.evaluate(() => shadowSettings(-1, 1, 4).color), [0, 0, 0])
    await page.click('#background')
    await page.click('#background')
    await page.click('#modes button:text("Raw")')
    assert.equal(await page.isVisible('#effectsToggle'), false)
    assert.equal(await page.isVisible('#effects'), false)
    assert.equal(await page.locator('#canvas').evaluate((el) => el.style.filter), '')
    await page.click('#modes button:text("Rendered")')
    assert.equal(await page.locator('#files a').first().getAttribute('href'), url)
}

;(async () => {
    const browser = await chromium.launch({
        channel: 'chrome',
        headless: true,
        args: ['--enable-unsafe-swiftshader'],
    })
    try {
        const page = await browser.newPage()
        page.setDefaultTimeout(10000)
        await test(page)
        console.log('Generation, cancellation, tab switching, missing glyph and shader effects passed.')
        const cpu = await browser.newPage({ viewport: { width: 1024, height: 768 } })
        await cpu.addInitScript(() => {
            Object.defineProperty(navigator, 'userAgentData', { value: { platform: 'macOS', brands: [] } })
            const getContext = HTMLCanvasElement.prototype.getContext
            HTMLCanvasElement.prototype.getContext = function (type, ...rest) {
                return type === 'webgl2' ? null : getContext.call(this, type, ...rest)
            }
        })
        await cpu.goto(pathToFileURL(path.join(__dirname, 'index.html')).href)
        await cpu.selectOption('[data-k=type]', 'mtsdf')
        await cpu.waitForFunction(() => image?.n === 4 && layoutData)
        await testPerspective(cpu, 'Meta')
        await testIsolines(cpu, '3')
        await testEffects(cpu)
        await testCoverage(cpu)
        await testShadow(cpu)
        await testPixelGrid(cpu)
        console.log('Software text effects passed.')
    } finally {
        await browser.close()
    }
})()
