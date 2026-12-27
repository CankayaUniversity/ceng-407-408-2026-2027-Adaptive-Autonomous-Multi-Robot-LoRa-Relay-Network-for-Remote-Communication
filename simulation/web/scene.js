"use strict";
// 3D view: a small WebGL2 renderer without libraries. World axes: x east, y north, z up, metres.
const Scene = (() => {
  let gl, prog, loc = {}, stat = null, carMesh, groundTex, vp = null, W = 1, H = 1;
  const cam = { x: 0, y: 0, yaw: -Math.PI / 2, pitch: 0.75, dist: 1150 }, goal = { ...cam };
  let half = [700, 400], heightAt = () => 0;
  const look = { snow: 0, wet: 0, fog: 0, dark: 0 };

  const VS = `#version 300 es
  layout(location=0) in vec3 p; layout(location=1) in vec3 n; layout(location=2) in vec4 c;
  uniform mat4 vp; uniform vec4 place; uniform float size; out vec3 w; out vec3 nn; out vec4 cc;
  void main(){ float s=sin(place.w), k=cos(place.w); mat2 r=mat2(k,s,-s,k);
    vec3 q=vec3(r*(p.xy*size),p.z*size)+place.xyz; w=q; nn=vec3(r*n.xy,n.z); cc=c; gl_Position=vp*vec4(q,1.); }`;
  const FS = `#version 300 es
  precision highp float; in vec3 w; in vec3 nn; in vec4 cc; out vec4 o;
  uniform vec3 eye; uniform vec3 sky; uniform vec4 look; uniform vec3 tint; uniform vec2 half_; uniform sampler2D tex;
  void main(){ vec3 n=normalize(nn), c=cc.rgb; float kind=cc.a;
    if(kind>2.5) c=mix(c,tint,step(3.5,kind)); 
    if(kind>1.5&&kind<2.5) c=texture(tex,w.xy/half_*.5+.5).rgb;
    if(kind>.5&&kind<1.5&&abs(n.z)<.5){ vec2 p=vec2(dot(w.xy,vec2(-n.y,n.x)),w.z)/vec2(3.4,3.2); vec2 f=fract(p);
      float win=step(.28,f.x)*step(f.x,.72)*step(.3,f.y)*step(f.y,.75);
      float fade=1.-smoothstep(.15,.6,max(fwidth(p.x),fwidth(p.y)));
      c=mix(c,vec3(.27,.33,.38),(win*fade+.2*(1.-fade))*.75); }
    c*=1.-.22*look.y;
    c=mix(c,vec3(.94,.96,.98),look.x*(kind>2.5?.0:smoothstep(.3,.9,n.z)*.85));
    float l=.5+.62*max(dot(n,normalize(vec3(-.5,-.45,.74))),0.);
    c*=mix(l,.8,look.w*.6)*(1.-.35*look.w);
    float d=distance(w,eye); c=mix(c,sky,1.-exp(-d*look.z));
    o=vec4(c,1.); }`;

  function init(canvas) {
    gl = canvas.getContext("webgl2", { antialias: true });
    if (!gl) return false;
    const sh = (t, s) => { const x = gl.createShader(t); gl.shaderSource(x, s); gl.compileShader(x); if (!gl.getShaderParameter(x, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(x)); return x; };
    prog = gl.createProgram();
    gl.attachShader(prog, sh(gl.VERTEX_SHADER, VS)); gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, FS));
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(prog));
    for (const u of ["vp", "place", "size", "eye", "sky", "look", "tint", "half_"]) loc[u] = gl.getUniformLocation(prog, u);
    groundTex = gl.createTexture();
    carMesh = upload(carGeometry());
    return true;
  }

  class Mesh {
    constructor() { this.v = []; }
    tri(a, b, c, col, k, n) {
      if (!n) { const u = sub(b, a), v = sub(c, a); n = norm(cross(u, v)); }
      for (const p of [a, b, c]) this.v.push(...p, ...n, ...col, k);
    }
    quad(a, b, c, d, col, k, n) { this.tri(a, b, c, col, k, n); this.tri(a, c, d, col, k, n); }
    box(x, y, z, hx, hy, h, rot, col, k = 0, top = col) {
      const c = Math.cos(rot), s = Math.sin(rot), P = (i, j, t) => [x + i * hx * c - j * hy * s, y + i * hx * s + j * hy * c, z + t];
      const b = [P(-1, -1, 0), P(1, -1, 0), P(1, 1, 0), P(-1, 1, 0)], t = [P(-1, -1, h), P(1, -1, h), P(1, 1, h), P(-1, 1, h)];
      for (let i = 0; i < 4; i++) { const j = (i + 1) % 4; this.quad(b[i], b[j], t[j], t[i], col, k); }
      this.quad(...t, top, k === 1 ? 0 : k);
    }
    cone(x, y, z, r, h, col, k = 0, seg = 6) {
      for (let i = 0; i < seg; i++) {
        const a = i / seg * 6.2832, b = (i + 1) / seg * 6.2832;
        this.tri([x + r * Math.cos(a), y + r * Math.sin(a), z], [x + r * Math.cos(b), y + r * Math.sin(b), z], [x, y, z + h], col, k);
      }
    }
  }
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = (a) => { const l = Math.hypot(...a) || 1; return a.map((v) => v / l); };

  function upload(mesh, old) {
    const m = old || { vao: gl.createVertexArray(), buf: gl.createBuffer() };
    gl.bindVertexArray(m.vao); gl.bindBuffer(gl.ARRAY_BUFFER, m.buf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(mesh.v), gl.STATIC_DRAW);
    [[0, 3, 0], [1, 3, 12], [2, 4, 24]].forEach(([i, n, o]) => { gl.enableVertexAttribArray(i); gl.vertexAttribPointer(i, n, gl.FLOAT, false, 40, o); });
    m.n = mesh.v.length / 10;
    return m;
  }

  // Vehicle drawn about 1 m long and scaled up so that it stays visible from far away.
  function carGeometry() {
    const m = new Mesh(), dark = [.13, .13, .14], grey = [.75, .76, .77];
    m.box(0, 0, .14, .5, .3, .2, 0, [1, 1, 1], 4); m.box(-.08, 0, .34, .27, .2, .12, 0, grey, 3);
    for (const x of [-.3, .3]) for (const y of [-.34, .34]) m.box(x, y, 0, .16, .06, .3, 0, dark, 3);
    m.box(-.2, 0, .46, .02, .02, .95, 0, dark, 3); m.box(-.2, 0, 1.41, .05, .05, .16, 0, [.85, .2, .15], 3);
    return m;
  }

  const rand = (n) => { const x = Math.sin(n * 127.1 + 311.7) * 43758.5453; return x - Math.floor(x); };

  function build(site, obstacles, heightFn, paintGround) {
    half = [site.halfW, site.halfH]; heightAt = heightFn;
    const m = new Mesh(), nx = site.hills ? 80 : 1, ny = site.hills ? 48 : 1;
    const at = (i, j) => { const x = (i / nx * 2 - 1) * half[0], y = (j / ny * 2 - 1) * half[1]; return [x, y, heightAt(x, y)]; };
    for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) m.quad(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1), [0, 0, 0], 2);
    const skirt = 14, dirt = [.55, .5, .43], e = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
    if (!site.hills) for (let i = 0; i < 4; i++) { const a = e[i], b = e[(i + 1) % 4]; m.quad([a[0] * half[0], a[1] * half[1], -skirt], [b[0] * half[0], b[1] * half[1], -skirt], [b[0] * half[0], b[1] * half[1], 0], [a[0] * half[0], a[1] * half[1], 0], dirt, 0); }
    obstacles.forEach((o, n) => {
      const z = heightAt(o.x, o.y), r = rand(Math.round(o.x * 7 + o.y * 13));
      if (o.kind === 0) { // building
        const pal = [[.86, .8, .7], [.79, .74, .69], [.83, .72, .63], [.76, .78, .79], [.9, .87, .8]][Math.floor(r * 5)];
        m.box(o.x, o.y, z - 2, o.hx, o.hy, o.h + 2, o.rot, pal, 1, pal.map((v) => v * .82));
        if (o.h > 10) m.box(o.x + (r - .5) * o.hx, o.y, z + o.h, 2.5, 2, 2.4, o.rot, [.6, .6, .6]);
      } else if (o.kind === 1) { // rubble: tilted slabs
        const k = Math.max(7, Math.min(26, Math.round(o.hx * o.hy / 14)));
        for (let i = 0; i < k; i++) {
          const a = (rand(i * 3 + r * 99) * 2 - 1) * .8, b = (rand(i * 5 + r * 77) * 2 - 1) * .8, c = Math.cos(o.rot), s = Math.sin(o.rot), g = .5 + .22 * rand(i + r * 9);
          const u = 1 - Math.max(Math.abs(a), Math.abs(b)) * .7;
          m.box(o.x + a * o.hx * c - b * o.hy * s, o.y + a * o.hx * s + b * o.hy * c, z - .5, o.hx * .28, o.hy * .22, .5 + o.h * u * (.5 + .5 * rand(i * 11)), rand(i * 7) * 3, [g, g * .95, g * .87]);
        }
      } else if (o.kind === 2) { // trees
        const k = Math.max(4, Math.min(60, Math.round(o.hx * o.hy / 26))), c = Math.cos(o.rot), s = Math.sin(o.rot);
        for (let i = 0; i < k; i++) {
          const a = (rand(i * 3.3 + n) * 2 - 1) * o.hx * .94, b = (rand(i * 7.7 + n * 3) * 2 - 1) * o.hy * .94, x = o.x + a * c - b * s, y = o.y + a * s + b * c, zt = heightAt(x, y);
          const h = o.h * (.75 + .5 * rand(i * 1.7)), g = .33 + .13 * rand(i * 2.9);
          m.box(x, y, zt, .35, .35, h * .3, 0, [.36, .27, .2]); m.cone(x, y, zt + h * .2, h * .27, h * .5, [g * .62, g, g * .5]); m.cone(x, y, zt + h * .48, h * .2, h * .52, [g * .7, g * 1.12, g * .55]);
        }
      } else if (o.kind === 3) { // truck: container and cab
        const c = Math.cos(o.rot), s = Math.sin(o.rot);
        m.box(o.x - 1.2 * c, o.y - 1.2 * s, z + 1, o.hx - 1.2, o.hy, 2.8, o.rot, [.72, .2, .16]); m.box(o.x + (o.hx - 1) * c, o.y + (o.hx - 1) * s, z + .5, 1, o.hy * .95, 2.3, o.rot, [.92, .92, .9]);
        m.box(o.x, o.y, z, o.hx * .95, o.hy * .8, 1, o.rot, [.15, .15, .16]);
      } else m.box(o.x, o.y, z - .5, o.hx, o.hy, o.h + .5, o.rot, [.62, .57, .52]);
    });
    stat = upload(m, stat);
    ground(paintGround);
  }

  function ground(paint) {
    const c = document.createElement("canvas"); c.width = 2048; c.height = Math.round(2048 * half[1] / half[0]);
    const g = c.getContext("2d"), k = c.width / (2 * half[0]);
    g.setTransform(k, 0, 0, k, c.width / 2, c.height / 2); // canvas y = world y (texture not flipped)
    paint(g);
    gl.bindTexture(gl.TEXTURE_2D, groundTex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, c);
    gl.generateMipmap(gl.TEXTURE_2D);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE); gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  }

  function matrices() {
    const cp = Math.cos(cam.pitch), eye = [cam.x + cam.dist * cp * Math.cos(cam.yaw), cam.y + cam.dist * cp * Math.sin(cam.yaw), cam.dist * Math.sin(cam.pitch) + heightAt(cam.x, cam.y)];
    const f = norm(sub([cam.x, cam.y, heightAt(cam.x, cam.y)], eye)), r = norm(cross(f, [0, 0, 1])), u = cross(r, f), d = (a) => -(a[0] * eye[0] + a[1] * eye[1] + a[2] * eye[2]);
    const t = 1 / Math.tan(.36), a = W / H, near = Math.max(.5, cam.dist * .02), far = cam.dist + 5000, A = (far + near) / (near - far), B = 2 * far * near / (near - far);
    const v = [r[0], u[0], -f[0], 0, r[1], u[1], -f[1], 0, r[2], u[2], -f[2], 0, d(r), d(u), -d(f), 1], o = new Float32Array(16);
    for (let c = 0; c < 4; c++) { o[c * 4] = v[c * 4] * t / a; o[c * 4 + 1] = v[c * 4 + 1] * t; o[c * 4 + 2] = v[c * 4 + 2] * A + v[c * 4 + 3] * B; o[c * 4 + 3] = -v[c * 4 + 2]; }
    vp = { m: o, eye, f, r, u, t, a };
  }

  function project(x, y, z) {
    const m = vp.m, w = m[3] * x + m[7] * y + m[11] * z + m[15];
    if (w < .1) return null;
    return [((m[0] * x + m[4] * y + m[8] * z + m[12]) / w * .5 + .5) * W, (.5 - (m[1] * x + m[5] * y + m[9] * z + m[13]) / w * .5) * H, w];
  }

  // Ground point under a screen position.
  function pick(sx, sy) {
    const nx = (sx / W * 2 - 1) * vp.a / vp.t, ny = (1 - sy / H * 2) / vp.t, d = norm([0, 1, 2].map((i) => vp.f[i] + vp.r[i] * nx + vp.u[i] * ny));
    if (d[2] > -.01) return null;
    let z = 0, p;
    for (let i = 0; i < 6; i++) { const t = (z - vp.eye[2]) / d[2]; p = [vp.eye[0] + d[0] * t, vp.eye[1] + d[1] * t]; z = heightAt(p[0], p[1]); }
    return Math.abs(p[0]) <= half[0] && Math.abs(p[1]) <= half[1] ? p : null;
  }

  function draw(canvas, cars, sky, dt) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    W = canvas.clientWidth; H = canvas.clientHeight;
    if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) { canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr); }
    const k = 1 - Math.exp(-dt * 5);
    for (const q in cam) cam[q] += (goal[q] - cam[q]) * k;
    matrices();
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.clearColor(...sky, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.useProgram(prog);
    gl.uniformMatrix4fv(loc.vp, false, vp.m); gl.uniform3fv(loc.eye, vp.eye); gl.uniform3fv(loc.sky, sky);
    gl.uniform4f(loc.look, look.snow, look.wet, .00008 + look.fog * .6 / cam.dist, look.dark); gl.uniform2fv(loc.half_, half);
    gl.bindTexture(gl.TEXTURE_2D, groundTex);
    if (stat) { gl.uniform4f(loc.place, 0, 0, 0, 0); gl.uniform1f(loc.size, 1); gl.uniform3f(loc.tint, 1, 1, 1); gl.bindVertexArray(stat.vao); gl.drawArrays(gl.TRIANGLES, 0, stat.n); }
    gl.bindVertexArray(carMesh.vao);
    for (const c of cars) { gl.uniform4f(loc.place, c.x, c.y, heightAt(c.x, c.y), c.heading); gl.uniform1f(loc.size, carSize()); gl.uniform3fv(loc.tint, c.color); gl.drawArrays(gl.TRIANGLES, 0, carMesh.n); }
  }
  const carSize = () => Math.max(.7, cam.dist * .022);

  return { init, build, ground, draw, project, pick, cam, goal, look, carSize, size: () => [W, H], height: (x, y) => heightAt(x, y) };
})();
