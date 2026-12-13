const canvas = $('canvas'),
    stage = $('stage')
let image = null,
    mode = 1,
    zoom = 0,
    dx = 0,
    dy = 0,
    yaw = 0,
    tilt = 0,
    drag,
    bg = 0
const backgrounds = ['#0a0d12', '#464d58', '#ebeef2']
const gl = canvas.getContext('webgl2', { alpha: true, antialias: false, depth: true })
let program,
    textView = true,
    layoutData = null
// Shadron writes six vertices per glyph. Read the original plane and texture
// coordinates so line breaks, font fallback and kerning use its exact layout.
function parseLayout(script) {
    const size = script.match(/const vec2 textSize = vec2\(([^)]+)\)/)
    if (!size) return null
    const [w, h] = size[1].split(',').map(Number)
    const quads = []
    for (const line of script.split('textQuadVertices = {')[1].split('};')[0].trim().split('\n')) {
        const values = line.split(',').map(Number)
        if (values.length < 24) continue
        const [l, b, u, v, r, , right, , , t, , top] = values
        quads.push({ x: l, y: -t, w: r - l, h: t - b, u, v: 1 - top, du: right - u, dv: top - v })
    }
    const unit = quads.length ? quads[0].w / (quads[0].du * image.w) : 1
    return { w: w || 1, h: h || 1, quads, unit }
}
function showText(enabled) {
    textView = enabled
    $('typeset').classList.toggle('active', enabled)
    $('sheet').classList.toggle('active', !enabled)
    if (image)
        $('empty').textContent = enabled && !layoutData?.quads.length ? 'No visible glyphs in this text' : ''
    reframe()
}
$('sheet').onclick = () => showText(false)
$('typeset').onclick = () => showText(true)
const effects = $('effects'),
    effectsToggle = $('effectsToggle')
function openEffects(open) {
    effects.hidden = !open
    effectsToggle.setAttribute('aria-expanded', String(open))
}
effectsToggle.onclick = () => openEffects(effects.hidden)
document.addEventListener('pointerdown', (e) => {
    if (!effects.hidden && !effects.contains(e.target) && !effectsToggle.contains(e.target))
        openEffects(false)
})
effects.oninput = () => {
    updateEffects()
    draw()
}
const density = $('isolineDensity')
function syncDensity() {
    density.value = s.isolineDensity ?? defaultDensity(s.atlas)
    const compare = image?.n === 4 && $('channel').selectedIndex === 2
    $('isolineStyle').disabled = compare
    $('isolineStyle').value = compare || s.classicIsolines ? 'classic' : 'color'
    $('densityValue').value = density.value + '×'
    density.setAttribute('aria-valuetext', density.value + ' times')
}
$('isolineStyle').onchange = (e) => {
    s.classicIsolines = e.target.value === 'classic'
    draw()
}
density.oninput = () => {
    s.isolineDensity = density.valueAsNumber
    syncDensity()
    draw()
}
function updateEffects() {
    $('isolineControl').hidden = mode !== 3
    syncDensity()
    const mask = ['hardmask', 'softmask'].includes(s.type)
    $('stroke').disabled = mask
    $('stroke').parentElement.title = mask ? 'Stroke requires an SDF' : ''
    $('strokeOptions').hidden = mask || !$('stroke').checked
    $('joinLabel').hidden = s.type !== 'mtsdf'
    effectsToggle.hidden = mode !== 1
    $('shadow').disabled = mask
    $('shadow').parentElement.title = mask ? 'Soft shadow requires an SDF' : ''
    $('shadowOptions').hidden = mask || !$('shadow').checked
    for (const el of $('shadowOptions').querySelectorAll('input')) {
        el.nextElementSibling.value = el.id === 'shadowOpacity' ? el.value + '%' : Number(el.value).toFixed(1)
    }
    effectsToggle.classList.toggle('active', !$('strokeOptions').hidden || !$('shadowOptions').hidden)
    $('strokeWarning').hidden = true
}
function shadowSettings(lo, hi, scale) {
    if (mode !== 1 || $('shadowOptions').hidden || !(hi > lo) || !$('shadowOpacity').valueAsNumber)
        return null
    // Softness is the full transition width. Limit each half to the stored
    // distances so saturated texels never reveal the glyph's bounding box.
    const radius = Math.max(0.5 / scale, $('shadowSoftness').valueAsNumber / 2)
    const limited = radius > Math.min(-lo, hi)
    const note = $('shadowNote')
    if (limited !== note.classList.contains('limited')) {
        note.classList.toggle('limited', limited)
        note.textContent = limited
            ? 'Increase SDF range for more softness'
            : 'Offsets and softness in SDF pixels'
    }
    const slope = (available) => (hi - lo) / (2 * Math.max(1e-6, Math.min(radius, available)))
    return {
        x: $('shadowX').valueAsNumber * scale,
        y: $('shadowY').valueAsNumber * scale,
        opacity: $('shadowOpacity').valueAsNumber / 100,
        outside: slope(-lo),
        inside: slope(hi),
        color: bg === 0 ? [173 / 255, 161 / 255, 1] : [0, 0, 0],
    }
}
// Keep the requested width independent of range. Reserve half a texel for
// bilinear sampling and half a screen pixel for the coverage ramp.
function strokeSettings(lo, hi, scale) {
    if (mode !== 1 || $('strokeOptions').hidden || !(hi > lo)) return null
    const placement = $('position').value
    const size = Number($('thickness').value)
    const outer = placement === 'Center' ? size / 2 : placement === 'Outer' ? size : 0
    const inner = size - outer
    $('widthValue').textContent = size.toFixed(2) + ' SDF px'
    $('thickness').setAttribute('aria-valuetext', $('widthValue').textContent)
    const margin = 0.5 + 0.5 / scale
    const sides = []
    if (outer && outer + margin > -lo) sides.push('outer')
    if (inner && inner + margin > hi) sides.push('inner')
    const warning = $('strokeWarning')
    warning.hidden = !sides.length
    const message = sides.length
        ? 'Increase the ' + sides.join(' and ') + ' distance range to avoid a clipped stroke.'
        : ''
    if (warning.textContent !== message) warning.textContent = message
    // Avoid painting saturated background texels when the request exceeds the range.
    const limit = (width, available) => Math.max(0, Math.min(width, available * 0.99)) / (hi - lo)
    return {
        inner: limit(inner, hi),
        outer: limit(outer, -lo),
        rounded: image.n === 4 && $('join').value === 'Rounded',
    }
}
// The 2D scale or the local scales from the inverse projection, in physical pixels.
function screenRange(span, sx, sy) {
    return Math.max(1, span * 0.5 * (sx + sy))
}
function initGL() {
    program = gl.createProgram()
    function compile(kind, source) {
        const shader = gl.createShader(kind)
        gl.shaderSource(shader, '#version 300 es\n' + source)
        gl.compileShader(shader)
        if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(shader))
        gl.attachShader(program, shader)
    }
    compile(
        gl.VERTEX_SHADER,
        `
        uniform vec2 screen;
        uniform vec4 rect;
        uniform vec3 axisX, axisY;
        out vec2 st;
        void main(){
            st=vec2(gl_VertexID&1,gl_VertexID>>1);
            vec2 p=rect.xy+st*rect.zw-.5*screen;
            // All glyphs and shadow quads share one tilted plane.
            vec3 projected=axisX*p.x+axisY*p.y;
            gl_Position=vec4(projected.xy*vec2(2.,-2.)/screen,0.,1.-projected.z);
        }`,
    )
    compile(
        gl.FRAGMENT_SHADER,
        `
        precision highp float;
        precision highp sampler2D;
        uniform sampler2D field;
        in vec2 st;
        uniform vec4 region;
        uniform int mask;
        uniform vec2 distanceInfo;
        uniform float isoFrequency;
        uniform bool colorContours, pixelGrid;
        uniform float pixelRatio;
        float gridCoverage;
        float screenPxRange;
        uniform int mode, channel, count;
        uniform float ink;
        uniform vec3 stroke;
        uniform vec3 shadow, shadowColor;
        out vec4 color;
        vec4 sampleAt(ivec2 p) {
            return texelFetch(field,clamp(p,ivec2(0),textureSize(field,0)-1),0);
        }
        // Keep saturated texels transparent outside and opaque inside,
        // even when the remaining distance range is under half a pixel.
        float coverage(float sampleValue, float threshold) {
            float margin = sampleValue < threshold ? threshold : 1.-threshold;
            float scale = max(screenPxRange,.5/max(margin,1e-6));
            return clamp((sampleValue-threshold)*scale+.5,0.,1.);
        }
        void shade(){
            vec2 p=(region.xy+st*region.zw)*vec2(textureSize(field,0))-.5;
            // MSDFgen's perspective formula in texel coordinates. Differentiate
            // before rounding, sampling, or branching on individual fragments.
            vec2 dx=dFdx(p), dy=dFdy(p);
            vec2 scales=inversesqrt(max(dx*dx+dy*dy,vec2(1e-16)));
            // Strengthen only the part of the texel grid covered by the SDF.
            vec2 gridDistance=abs(fract(p+.5)-.5)*scales/pixelRatio;
            gridCoverage=clamp(1.-min(gridDistance.x,gridDistance.y),0.,1.);
            screenPxRange=max(.5*distanceInfo.y*(scales.x+scales.y),1.);
            if(mask==2)p=floor(p+.5);
            ivec2 i=ivec2(floor(p));
            vec2 f=fract(p);
            vec4 v=mix(mix(sampleAt(i),sampleAt(i+ivec2(1,0)),f.x),
                       mix(sampleAt(i+ivec2(0,1)),sampleAt(i+1),f.x),f.y);
            if(count==1) v.rgb=vec3(v.r);
            float median=max(min(v.r,v.g),min(max(v.r,v.g),v.b));
            if (shadow.z > 0.) {
                float dist = (count==4 ? v.a : median)-distanceInfo.x;
                float t = .5 + dist*(dist<0. ? shadow.x : shadow.y);
                float a = shadow.z*smoothstep(0.,1.,t);
                color = vec4(shadowColor*a,a);
                gl_FragDepth = .5;
                return;
            }
            // Preserve a whole sample for Raw and Isolines. MAX on RGB would
            // mix unrelated edge colors and MAX on contours would keep interior seams.
            float sd=channel==0?median:v.a;
            gl_FragDepth=.5+atan(sd)*.318309886;
            if(mode==0) {
                v=clamp(v,0.,1.);
                color=channel==2?vec4(v.rgb*v.a,v.a):vec4(channel==1?vec3(v.a):v.rgb,1.);
                return;
            }
            vec2 d=channel==0?vec2(median):channel==1?vec2(v.a):vec2(median,v.a);
            if(stroke.x + stroke.y > 0.){
                float dist = stroke.z > .5 ? v.a : median;
                float fill = coverage(d.x,distanceInfo.x);
                float edge = stroke.x > 0. ? min(fill,coverage(dist,distanceInfo.x+stroke.x)) : fill;
                float alpha = stroke.y > 0. ? max(fill,coverage(dist,distanceInfo.x-stroke.y)) : fill;
                color = vec4(vec3(ink*edge)+vec3(1.,.706,.235)*(alpha-edge),alpha);
                return;
            }
            if(mode!=2 && !(mask!=0 && mode==1)){
                vec2 px=(d-distanceInfo.x)*screenPxRange;
                vec2 coverageMask=clamp(px+.5,0.,1.);
                if(mode==3){
                    vec2 phase=abs(fract((d-distanceInfo.x)*isoFrequency+.5)-.5);
                    float spacing=screenPxRange/isoFrequency;
                    vec2 line=phase*max(2.,spacing);
                    vec2 valid=step(vec2(.000001),d)*step(d,vec2(.999999));
                    // Suppress aliasing when secondary contours approach one pixel apart.
                    vec2 contours=1.-smoothstep(vec2(.15),vec2(1.),line);
                    vec2 outline=1.-smoothstep(vec2(.15),vec2(1.),abs(px));
                    if(colorContours){
                        vec3 tint=px.x<0. ? vec3(.34,.72,1.) : vec3(1.,.706,.235);
                        vec3 base=mix(vec3(.045,.055,.08),vec3(.21,.17,.14),coverageMask.x);
                        float strength=contours.x*clamp(spacing-.9,0.,1.)*valid.x*
                                       step(.5,abs(d.x-distanceInfo.x)*isoFrequency);
                        color=vec4(mix(mix(base,tint,strength),vec3(1.),outline.x*valid.x),1.);
                        return;
                    }
                    d=coverageMask*.35+.65*max(outline,contours*clamp(spacing-.9,0.,1.))*valid;
                } else d=coverageMask;
            }
            vec3 c=vec3(d.y,.5*(d.x+d.y),d.x);
            if(mode==1){
                float alpha=max(d.x,d.y);
                color=vec4(ink>.5?c:vec3(alpha)-c,alpha);
            } else color=vec4(c,1.);
        }
        void main(){
            shade();
            if(pixelGrid && shadow.z==0.) {
                color.rgb=mix(color.rgb,vec3(.52,.56,.63)*color.a,.46*gridCoverage);
            }
        }`,
    )
    gl.linkProgram(program)
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program))
    gl.useProgram(program)
    gl.bindTexture(gl.TEXTURE_2D, gl.createTexture())
    // Linear data formats, explicit level-zero texelFetch and manual bilinear interpolation.
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAX_LEVEL, 0)
    gl.pixelStorei(gl.UNPACK_COLORSPACE_CONVERSION_WEBGL, gl.NONE)
    for (const k of [gl.TEXTURE_MIN_FILTER, gl.TEXTURE_MAG_FILTER])
        gl.texParameteri(gl.TEXTURE_2D, k, gl.NEAREST)
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1)
}
function setImage(buffer) {
    image = null
    $('channel').hidden = true
    if (buffer) {
        const [w, h, n, lo, hi, bytes] = new Float32Array(buffer, 0, 6)
        const pixels = bytes === 1 ? new Uint8Array(buffer, 24) : new Float32Array(buffer, 24)
        image = { w, h, n, lo, hi, pixels, bytes }
        $('channel').hidden = n !== 4
        if (gl) {
            if (!program) initGL()
            const fmt = [, gl.RED, , gl.RGB, gl.RGBA][n]
            const storage =
                bytes === 1 ? [, gl.R8, , gl.RGB8, gl.RGBA8][n] : [, gl.R32F, , gl.RGB32F, gl.RGBA32F][n]
            gl.texImage2D(
                gl.TEXTURE_2D,
                0,
                storage,
                w,
                h,
                0,
                fmt,
                bytes === 1 ? gl.UNSIGNED_BYTE : gl.FLOAT,
                pixels,
            )
            if (gl.getError()) throw Error('Preview texture exceeds device limits.')
        }
    }
    updateEffects()
    draw()
}
function scaleFactor() {
    const box = textView && layoutData ? layoutData : image
    return zoom || Math.min((stage.clientWidth * 0.86) / box.w, (stage.clientHeight * 0.8) / box.h)
}
// Screen and plane coordinates share the viewport center as their origin.
function cameraFor(width, height) {
    // Tilt around the horizontal axis first, then yaw around the vertical axis.
    const cx = Math.cos(yaw),
        sx = Math.sin(yaw),
        cy = Math.cos(tilt),
        sy = Math.sin(tilt)
    const focal = Math.max(height * 1.6, width * 0.85)
    return {
        cx,
        cy,
        skew: sx * sy,
        depthX: sx / focal,
        depthY: (cx * sy) / focal,
        inverseX: (sx * cy) / focal,
        inverseY: sy / focal,
    }
}
function unproject(x, y, { cx, cy, skew, inverseX, inverseY }) {
    const denom = cx * cy + x * inverseX + y * inverseY
    if (denom < 0.025) return null
    return { x: (cy * x + skew * y) / denom, y: (cx * y) / denom }
}
// The grid and all glyphs use the same plane origin and camera.
const gridPlane = $('gridPlane')
let gridState = ''
function drawGrid(w, h, ratio, texel) {
    if (gridPlane.hidden || !w || !h || !(texel > 0) || !Number.isFinite(texel)) return
    // Both layers use the first texel center as their origin. Coarse grid
    // points remain in place when the spacing subdivides down to one texel.
    const texture = !textView && image
    const target = 32
    const stride = 2 ** Math.round(Math.log2(target / texel))
    const step = texel * (texture ? Math.max(1, stride) : stride)
    gridPlane.classList.toggle('texels', !!texture && step === texel)
    const ox = (dx - (texture ? ((image.w - 1) * texel) / 2 : 0)) % step,
        oy = (dy - (texture ? ((image.h - 1) * texel) / 2 : 0)) % step
    const state = [w, h, ratio, step, ox, oy, yaw, tilt, bg].join(',')
    if (gridState === state) return
    gridState = state
    gridPlane.width = Math.round(w * ratio)
    gridPlane.height = Math.round(h * ratio)
    const ctx = gridPlane.getContext('2d')
    ctx.setTransform(ratio, 0, 0, ratio, gridPlane.width / 2, gridPlane.height / 2)
    const { cx, cy, skew, depthX, depthY, inverseX, inverseY } = cameraFor(w, h)
    const radius = 3 * Math.max(w, h)
    ctx.strokeStyle = bg === 2 ? '#17171c19' : '#ffffff0d'
    ctx.fillStyle = bg === 2 ? '#42425088' : '#90909c80'
    ctx.beginPath()
    // Clip each grid line in homogeneous coordinates before dividing by depth.
    // For a line (x,y,d) + t*(vx,vy,vd), visible points satisfy |x| <= w*d/2
    // and |y| <= h*d/2. Only visit intersections inside that interval.
    function line(x, y, d, vx, vy, vd, dots) {
        let lo = -radius,
            hi = radius
        function clip(a, b) {
            if (b > 0) lo = Math.max(lo, -a / b)
            else if (b < 0) hi = Math.min(hi, -a / b)
            else if (a < 0) hi = -Infinity
        }
        clip((w * d) / 2 + x, (w * vd) / 2 + vx)
        clip((w * d) / 2 - x, (w * vd) / 2 - vx)
        clip((h * d) / 2 + y, (h * vd) / 2 + vy)
        clip((h * d) / 2 - y, (h * vd) / 2 - vy)
        if (lo >= hi) return
        ctx.moveTo((x + vx * lo) / (d + vd * lo), (y + vy * lo) / (d + vd * lo))
        ctx.lineTo((x + vx * hi) / (d + vd * hi), (y + vy * hi) / (d + vd * hi))
        if (dots)
            for (let t = ox + step * Math.ceil((lo - ox) / step); t <= hi; t += step) {
                const depth = d + vd * t
                ctx.fillRect((x + vx * t) / depth - 1, (y + vy * t) / depth - 1, 2, 2)
            }
    }
    const count = Math.ceil(radius / step)
    for (let i = -count; i <= count; i++) {
        const u = ox + i * step,
            v = oy + i * step
        line(cx * u, 0, 1 - depthX * u, -skew, cy, -depthY, false)
        line(-skew * v, cy * v, 1 - depthY * v, cx, 0, -depthX, true)
    }
    ctx.stroke()
    // Fade distant, densely packed intersections before they reach the horizon.
    const norm = inverseX ** 2 + inverseY ** 2
    if (norm > 0) {
        const k = (-cx * cy) / norm
        const fade = ctx.createLinearGradient(k * inverseX, k * inverseY, 0, 0)
        fade.addColorStop(0.32, 'transparent')
        fade.addColorStop(0.95, 'black')
        ctx.globalCompositeOperation = 'destination-in'
        ctx.fillStyle = fade
        ctx.fillRect(-w / 2, -h / 2, w, h)
    }
}
function draw() {
    const ratio = window.devicePixelRatio || 1
    const W = (canvas.width = Math.round(stage.clientWidth * ratio)),
        H = (canvas.height = Math.round(stage.clientHeight * ratio))
    // Multiple redraws can share a drawing buffer before the next browser
    // composite. Never blend coverage over the previous preview.
    if (gl) gl.clear(gl.COLOR_BUFFER_BIT)
    const unit = textView ? layoutData?.unit : 1
    drawGrid(stage.clientWidth, stage.clientHeight, ratio, image && unit ? scaleFactor() * unit : 1)
    if (!image || !W || !H) return
    const { n, lo, hi } = image,
        scale = scaleFactor(),
        z = scale * ratio
    if (textView && !layoutData) return
    const { w, h, quads } = textView ? layoutData : image
    const x = (W - w * z) / 2 + dx * ratio,
        y = (H - h * z) / 2 + dy * ratio
    const ch = n === 4 ? $('channel').selectedIndex : 0
    const zero = hi === lo ? 0.5 : -lo / (hi - lo)
    const rects = quads || [{ x: 0, y: 0, w, h, u: 0, v: 0, du: 1, dv: 1 }]
    const stroke = strokeSettings(lo, hi, z * unit)
    const shadow = shadowSettings(lo, hi, z * unit)
    $('zoom').textContent = Math.round(scale * unit * 100) + '%'
    const mask = s.type === 'hardmask' ? 2 : s.type === 'softmask' ? 1 : 0
    const camera = cameraFor(W, H)
    // Space contours in distance units so perspective changes their projected
    // spacing, not which distance values they trace.
    // Keep multiple contours available even when fitting a large atlas.
    const colorContours = mode === 3 && !s.classicIsolines && ch !== 2
    const projectedSpan = (hi - lo || 1) * z * unit
    // At small scales, limit extra color bands to the available screen resolution.
    const isoFrequency = colorContours
        ? Math.min(Math.max(1, projectedSpan / 16) * density.valueAsNumber, Math.max(3, projectedSpan / 2))
        : Math.max(0.5, projectedSpan / 16) * density.valueAsNumber
    const pixelGrid = !gridPlane.hidden && gridPlane.classList.contains('texels')
    if (!gl) {
        const ctx = canvas.getContext('2d')
        const frame = ctx.createImageData(W, H)
        const depth = textView && (mode === 0 || mode === 3) ? new Float32Array(W * H).fill(-Infinity) : null
        function pass(offsetX, offsetY, shade) {
            for (const q of rects)
                drawCPU(
                    frame,
                    x + q.x * z + offsetX,
                    y + q.y * z + offsetY,
                    z,
                    ch,
                    zero,
                    hi - lo || 1,
                    q,
                    mask,
                    depth,
                    stroke,
                    shade,
                    camera,
                    isoFrequency,
                    colorContours,
                    pixelGrid ? ratio : 0,
                )
        }
        if (shadow) pass(shadow.x, shadow.y, shadow)
        pass(0, 0, null)
        ctx.putImageData(frame, 0, 0)
        return
    }
    gl.viewport(0, 0, W, H)
    const loc = (k) => gl.getUniformLocation(program, k)
    gl.uniform2f(loc('screen'), W, H)
    gl.uniform3f(loc('axisX'), camera.cx, 0, camera.depthX)
    gl.uniform3f(loc('axisY'), -camera.skew, camera.cy, camera.depthY)
    gl.uniform2f(loc('distanceInfo'), zero, hi - lo || 1)
    gl.uniform1f(loc('isoFrequency'), isoFrequency)
    gl.uniform1i(loc('colorContours'), colorContours)
    gl.uniform1i(loc('pixelGrid'), pixelGrid)
    gl.uniform1f(loc('pixelRatio'), ratio)
    gl.uniform1i(loc('mask'), mask)
    gl.uniform1i(loc('mode'), mode)
    gl.uniform1i(loc('count'), n)
    gl.uniform1i(loc('channel'), ch)
    gl.uniform1f(loc('ink'), bg === 2 ? 0 : 1)
    gl.uniform3f(loc('stroke'), stroke?.inner || 0, stroke?.outer || 0, stroke?.rounded ? 1 : 0)
    if (textView && (mode === 0 || mode === 3)) {
        gl.enable(gl.DEPTH_TEST)
        gl.clearDepth(0)
        gl.clear(gl.DEPTH_BUFFER_BIT)
        gl.depthFunc(gl.GREATER)
    } else {
        gl.enable(gl.BLEND)
        gl.blendEquation(textView && mode === 2 ? gl.MAX : gl.FUNC_ADD)
        gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA)
    }
    // Composite all shadows before any foreground glyphs. MAX keeps the
    // opacity uniform where adjacent glyphs' shadows overlap.
    if (shadow) {
        gl.blendEquation(gl.MAX)
        gl.uniform3f(loc('shadow'), shadow.outside, shadow.inside, shadow.opacity)
        gl.uniform3fv(loc('shadowColor'), shadow.color)
        drawRects(x + shadow.x, y + shadow.y)
        gl.blendEquation(gl.FUNC_ADD)
        gl.uniform3f(loc('shadow'), 0, 0, 0)
    }
    drawRects(x, y)
    gl.disable(gl.BLEND)
    gl.disable(gl.DEPTH_TEST)
    function drawRects(x, y) {
        for (const q of rects) {
            const l = x + q.x * z,
                t = y + q.y * z,
                rw = q.w * z,
                rh = q.h * z
            if (rw <= 0 || rh <= 0) continue
            gl.uniform4f(loc('rect'), l, t, rw, rh)
            gl.uniform4f(loc('region'), q.u, q.v, q.du, q.dv)
            gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4)
        }
    }
}
// Software equivalent for devices without WebGL 2.
function drawCPU(
    frame,
    x,
    y,
    z,
    ch,
    zero,
    span,
    q,
    mask,
    depth,
    stroke,
    shadow,
    camera,
    isoFrequency,
    colorContours,
    gridRatio,
) {
    const { w, h, n, pixels, bytes } = image
    const { width: W, height: H, data } = frame
    const zx = (q.w * z) / (q.du * w),
        zy = (q.h * z) / (q.dv * h)
    let scaleX = zx,
        scaleY = zy,
        range = screenRange(span, zx, zy)
    const { cx, cy, skew, depthX, depthY, inverseX, inverseY } = camera
    const rotated = yaw || tilt
    let leftBound = x,
        rightBound = x + q.w * z,
        topBound = y,
        bottomBound = y + q.h * z
    if (rotated) {
        leftBound = W
        topBound = H
        rightBound = bottomBound = 0
        // The projected corners bound this quad unless it crosses the camera.
        for (const u of [x - W / 2, x - W / 2 + q.w * z])
            for (const v of [y - H / 2, y - H / 2 + q.h * z]) {
                const d = 1 - depthX * u - depthY * v
                if (d <= 0) {
                    leftBound = topBound = 0
                    rightBound = W
                    bottomBound = H
                    continue
                }
                const px = W / 2 + (cx * u - skew * v) / d,
                    py = H / 2 + (cy * v) / d
                leftBound = Math.min(leftBound, px)
                rightBound = Math.max(rightBound, px)
                topBound = Math.min(topBound, py)
                bottomBound = Math.max(bottomBound, py)
            }
    }
    const nearest = mask === 2 ? Math.round : (v) => v
    const clamp = (a, b) => Math.max(0, Math.min(a, b))
    function coverage(value, threshold) {
        const margin = value < threshold ? threshold : 1 - threshold
        return clamp((value - threshold) * Math.max(range, 0.5 / Math.max(margin, 1e-6)) + 0.5, 1)
    }
    function contour(distance) {
        const t = clamp((distance - 0.15) / 0.85, 1)
        return 1 - t * t * (3 - 2 * t)
    }
    function transform(v) {
        if (mode === 2 || (mask && mode === 1)) return v
        const d = (v - zero) * range,
            alpha = clamp(d + 0.5, 1)
        if (mode !== 3) return alpha
        if (v < 0.000001 || v > 0.999999) return alpha * 0.35
        const phase = (v - zero) * isoFrequency
        const spacing = range / isoFrequency
        const line = Math.abs(phase - Math.round(phase)) * Math.max(2, spacing)
        return alpha * 0.35 + 0.65 * Math.max(contour(Math.abs(d)), contour(line) * clamp(spacing - 0.9, 1))
    }
    for (let j = Math.max(0, Math.ceil(topBound - 0.5)); j < Math.min(H, bottomBound - 0.5); j++) {
        const sy = j + 0.5 - H / 2
        for (let i = Math.max(0, Math.ceil(leftBound - 0.5)); i < Math.min(W, rightBound - 0.5); i++) {
            let u = i + 0.5 - x,
                v = j + 0.5 - y
            if (rotated) {
                const sx = i + 0.5 - W / 2
                const denom = cx * cy + sx * inverseX + sy * inverseY
                if (denom <= 0) continue
                const planeX = (cy * sx + skew * sy) / denom,
                    planeY = (cx * sy) / denom
                u = W / 2 - x + planeX
                v = H / 2 - y + planeY
                if (u < 0 || v < 0 || u >= q.w * z || v >= q.h * z) continue
                // Analytic derivatives of the inverse plane projection.
                scaleX = (zx * denom) / Math.hypot(cy - planeX * inverseX, skew - planeX * inverseY)
                scaleY = (zy * denom) / Math.hypot(planeY * inverseX, cx - planeY * inverseY)
                range = screenRange(span, scaleX, scaleY)
            }
            const py = nearest(clamp(q.v * h + v / zy - 0.5, h - 1)),
                top = Math.floor(py),
                fy = py - top
            const px = nearest(clamp(q.u * w + u / zx - 0.5, w - 1)),
                left = Math.floor(px),
                fx = px - left
            const a = (top * w + left) * n,
                b = left + 1 < w ? a + n : a,
                c = top + 1 < h ? w * n : 0
            const read = (k) =>
                ((pixels[a + k] * (1 - fx) + pixels[b + k] * fx) * (1 - fy) +
                    (pixels[a + c + k] * (1 - fx) + pixels[b + c + k] * fx) * fy) /
                (bytes === 1 ? 255 : 1)
            let r = read(0),
                g = n === 1 ? r : read(1),
                blue = n === 1 ? r : read(2),
                alpha = n === 4 ? read(3) : 1
            const rgb = Math.max(Math.min(r, g), Math.min(Math.max(r, g), blue))
            if (ch === 1) r = g = blue = alpha
            const median = ch === 1 ? alpha : rgb
            if (depth) {
                const sd = ch === 0 ? median : alpha
                if (sd <= depth[j * W + i]) continue
                depth[j * W + i] = sd
            }
            const k = 4 * (j * W + i)
            if (shadow) {
                const dist = (n === 4 ? alpha : rgb) - zero
                const t = clamp(0.5 + dist * (dist < 0 ? shadow.outside : shadow.inside), 1)
                const a = 255 * shadow.opacity * t * t * (3 - 2 * t)
                if (a > data[k + 3]) {
                    for (let c = 0; c < 3; c++) data[k + c] = 255 * shadow.color[c]
                    data[k + 3] = a
                }
                continue
            }
            if (colorContours) {
                const d = (median - zero) * range,
                    fill = clamp(d + 0.5, 1)
                const phase = (median - zero) * isoFrequency,
                    spacing = range / isoFrequency
                const valid = median >= 0.000001 && median <= 0.999999
                const line =
                    valid && Math.abs(phase) >= 0.5
                        ? contour(Math.abs(phase - Math.round(phase)) * Math.max(2, spacing)) *
                          clamp(spacing - 0.9, 1)
                        : 0
                const outline = valid ? contour(Math.abs(d)) : 0
                const tint = (outside, inside, ink) =>
                    outline +
                    (1 - outline) * ((outside + (inside - outside) * fill) * (1 - line) + line * ink)
                r = tint(0.045, 0.21, d < 0 ? 0.34 : 1)
                g = tint(0.055, 0.17, d < 0 ? 0.72 : 0.706)
                blue = tint(0.08, 0.14, d < 0 ? 1 : 0.235)
                alpha = 1
            } else if (stroke) {
                const dist = stroke.rounded ? alpha : rgb
                const fill = coverage(median, zero)
                const edge = stroke.inner ? Math.min(fill, coverage(dist, zero + stroke.inner)) : fill
                alpha = stroke.outer ? Math.max(fill, coverage(dist, zero - stroke.outer)) : fill
                const ink = bg === 2 ? 0 : edge
                r = ink + alpha - edge
                g = ink + 0.706 * (alpha - edge)
                blue = ink + 0.235 * (alpha - edge)
            } else if (mode) {
                const m = transform(median)
                blue = m
                r = ch === 2 ? transform(alpha) : m
                g = (r + blue) / 2
                alpha = mode === 1 ? Math.max(r, blue) : 1
            } else alpha = ch === 2 ? clamp(alpha, 1) : 1
            if (!alpha) continue
            if (mode === 1) {
                const under = (data[k + 3] / 255) * (1 - alpha)
                const scale = 255 / (alpha + under)
                const invert = bg === 2 && !stroke
                data[k] = ((invert ? alpha - r : r) + (under * data[k]) / 255) * scale
                data[k + 1] = ((invert ? alpha - g : g) + (under * data[k + 1]) / 255) * scale
                data[k + 2] = ((invert ? alpha - blue : blue) + (under * data[k + 2]) / 255) * scale
                alpha += under
            } else if (textView && mode === 2) {
                data[k] = Math.max(data[k], r * 255)
                data[k + 1] = Math.max(data[k + 1], g * 255)
                data[k + 2] = Math.max(data[k + 2], blue * 255)
            } else {
                data[k] = r * 255
                data[k + 1] = g * 255
                data[k + 2] = blue * 255
            }
            data[k + 3] = 255 * alpha
            if (gridRatio) {
                const gx = Math.abs(((u / zx) % 1) - 0.5) * scaleX,
                    gy = Math.abs(((v / zy) % 1) - 0.5) * scaleY
                const weight = 0.46 * clamp(1 - Math.min(gx, gy) / gridRatio, 1)
                data[k] += weight * (0.52 * 255 - data[k])
                data[k + 1] += weight * (0.56 * 255 - data[k + 1])
                data[k + 2] += weight * (0.63 * 255 - data[k + 2])
            }
        }
    }
}
function reframe() {
    zoom = dx = dy = 0
    draw()
}
function rotateView(angle, pitch) {
    const limit = (75 * Math.PI) / 180
    yaw = Math.max(-limit, Math.min(limit, angle))
    tilt = Math.max(-limit, Math.min(limit, pitch))
    $('level').hidden = !yaw && !tilt
    $('level').querySelector('span').textContent =
        'Yaw ' + Math.round((yaw * 180) / Math.PI) + '° · Tilt ' + Math.round((tilt * 180) / Math.PI) + '°'
    draw()
}
$('level').onclick = () => rotateView(0, 0)
function fit() {
    zoom = dx = dy = 0
    rotateView(0, 0)
}
function magnify(mult, x = 0, y = 0) {
    if (!image || (textView && !layoutData)) return
    const point = unproject(x, y, cameraFor(stage.clientWidth, stage.clientHeight))
    if (!point) return
    const old = scaleFactor()
    zoom = Math.max(0.005, Math.min(textView ? 65536 : 256, old * mult))
    dx = point.x + ((dx - point.x) * zoom) / old
    dy = point.y + ((dy - point.y) * zoom) / old
    draw()
}
$('plus').onclick = () => magnify(1.25)
$('minus').onclick = () => magnify(0.8)
$('zoom').onclick = () => {
    zoom = textView && layoutData ? 1 / layoutData.unit : 1
    dx = dy = 0
    rotateView(0, 0)
}
$('fit').onclick = fit
$('expand').onclick = () => $('viewer').classList.toggle('large')
document.addEventListener('keydown', (e) => {
    if (e.key !== 'Escape') return
    if (effects.hidden) $('viewer').classList.remove('large')
    else {
        openEffects(false)
        effectsToggle.focus()
    }
})
$('grid').onclick = () => {
    const active = gridPlane.hidden
    gridPlane.hidden = !active
    $('grid').classList.toggle('active', active)
    $('grid').setAttribute('aria-pressed', String(active))
    draw()
}
$('background').onclick = () => {
    bg = (bg + 1) % 3
    stage.style.backgroundColor = backgrounds[bg]
    updateEffects()
    draw()
}
$('channel').onchange = () => {
    syncDensity()
    draw()
}
for (const el of $('modes').children) {
    el.onclick = () => {
        $('modes').querySelector('.active').classList.remove('active')
        mode = Number(el.dataset.mode)
        openEffects(false)
        updateEffects()
        el.classList.add('active')
        draw()
    }
}
stage.onwheel = (e) => {
    if (!image || effects.contains(e.target) || $('isolineControl').contains(e.target)) return
    e.preventDefault()
    const r = stage.getBoundingClientRect()
    magnify(
        e.deltaY < 0 ? 1.12 : 1 / 1.12,
        e.clientX - r.left - r.width / 2,
        e.clientY - r.top - r.height / 2,
    )
}
function pointerOnPlane(e) {
    const r = canvas.getBoundingClientRect()
    return unproject(
        e.clientX - r.left - r.width / 2,
        e.clientY - r.top - r.height / 2,
        cameraFor(stage.clientWidth, stage.clientHeight),
    )
}
const useCommand = /Mac|iPhone|iPad/i.test(navigator.userAgentData?.platform || navigator.platform)
const rotateModifier = (e) => (useCommand ? e.metaKey : e.ctrlKey)
canvas.title =
    'Drag to pan · ' +
    (useCommand ? '⌘' : 'Ctrl') +
    '-drag to yaw and tilt · Scroll to zoom · Double-click to fit'
function showPivot(e) {
    $('pivot').hidden = !rotateModifier(e)
}
window.addEventListener('keydown', showPivot)
window.addEventListener('keyup', showPivot)
window.addEventListener('blur', () => {
    $('pivot').hidden = true
})
canvas.onpointerdown = (e) => {
    if (!e.isPrimary || e.button !== 0) return
    const start = pointerOnPlane(e)
    showPivot(e)
    if (!start && !rotateModifier(e)) return
    drag = rotateModifier(e)
        ? { rotate: true, x: e.clientX, y: e.clientY, yaw, tilt }
        : { x: start.x - dx, y: start.y - dy }
    canvas.setPointerCapture(e.pointerId)
}
canvas.onpointermove = (e) => {
    if (!drag || !e.isPrimary) return
    if (drag.rotate) {
        const sensitivity = Math.PI / Math.max(480, stage.clientHeight * 1.35)
        rotateView(
            drag.yaw - (e.clientX - drag.x) * sensitivity,
            drag.tilt + (drag.y - e.clientY) * sensitivity,
        )
        return
    }
    const point = pointerOnPlane(e)
    if (!point) return
    dx = point.x - drag.x
    dy = point.y - drag.y
    draw()
}
canvas.onlostpointercapture = () => (drag = null)
canvas.ondblclick = fit
new ResizeObserver(draw).observe(stage)
