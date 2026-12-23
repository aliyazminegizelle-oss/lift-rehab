/* Draws the 3D athlete in the same poses as the old stick figures.
   athlete.bin / athlete.jpg are a lightened copy of the rigged model. */
(function () {
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const len = a => Math.hypot(a[0], a[1], a[2]);
  const norm = a => mul(a, 1 / (len(a) || 1));
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const mix = (a, b, k) => add(a, mul(sub(b, a), k));

  const K = 110;           // drawing units per metre of the model
  let M = null, gl, cv, U, mats, hi;

  // Orthonormal frame with y along the bone; hint keeps the twist steady
  function basis(dir, hint, front) {
    const y = norm(dir);
    let x = front ? cross(y, hint) : sub(hint, mul(y, dot(hint, y)));
    if (len(x) < 1e-3) x = cross(y, [0, 0.3, 1]);
    x = norm(x);
    return [x, y, cross(x, y)];
  }

  // Skin matrix that carries bone (bind a -> b) onto the posed segment (A -> B)
  function place(i, name, a, b, A, B, lat, front) {
    const bd = sub(M.bind[b] || b, M.bind[a]), pd = sub(B, A);
    const f = Math.min(1.45, Math.max(0.45, len(pd) / (K * len(bd))));
    const Bb = basis(bd, front ? [0, 0, 1] : [1, 0, 0], front), Bp = basis(pd, lat, front), d = norm(bd);
    const cols = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(e => {
      const s = mul(add(e, mul(d, d[dot(e, [0, 1, 2])] * (f - 1))), K);   // stretch along the bone only
      return add(add(mul(Bp[0], dot(Bb[0], s)), mul(Bp[1], dot(Bb[1], s))), mul(Bp[2], dot(Bb[2], s)));
    });
    const o = M.bind[a];
    const t = sub(A, add(add(mul(cols[0], o[0]), mul(cols[1], o[1])), mul(cols[2], o[2])));
    mats.set([...cols[0], 0, ...cols[1], 0, ...cols[2], 0, ...t, 1], i * 16);
  }

  function skeleton(ex, J, p, hl) {
    const front = ex.view === 'front', face = ex.face || 1;
    const P = (q, z) => [q[0], -q[1], z || 0];
    const lat = front ? [0, 0, 1] : [0, 0, -face];   // front view passes "forward", side view the character's left
    // which stick-figure limb drives which side of the model
    const sides = front ? { Left: 'r', Right: 'l' } : face > 0 ? { Right: 'n', Left: 'f' } : { Left: 'n', Right: 'f' };

    const hip = front ? J.hip : J.hip, sh = front ? J.neck : J.sh;
    const ctl = front || !J.torsoCtl ? [(hip[0] + sh[0]) / 2, (hip[1] + sh[1]) / 2] : J.torsoCtl;
    const curve = k => P([0, 1].map(i => (1 - k) * (1 - k) * hip[i] + 2 * (1 - k) * k * ctl[i] + k * k * sh[i]));
    const up = norm(sub(P(sh), curve(0.8)));
    const neck = add(P(sh), mul(up, 6));
    const spine = [curve(0), curve(0.28), curve(0.55), curve(0.82), neck];
    const names = ['Hips', 'Spine02', 'Spine01', 'Spine', 'neck'];
    const head = P(J.head);
    const at = {
      Hips: [spine[0], spine[1]], Spine02: [spine[1], spine[2]], Spine01: [spine[2], spine[3]], Spine: [spine[3], spine[4]],
      neck: [neck, mix(neck, head, 0.45)], Head: [mix(neck, head, 0.45), mix(neck, head, 1.45)],
    };
    const next = { Hips: 'Spine02', Spine02: 'Spine01', Spine01: 'Spine', Spine: 'neck', neck: 'Head', Head: 'head_end' };
    const end = {};
    // hips and head keep their natural length
    for (const n of names.concat('Head')) end[n] = next[n];
    at.Head[1] = add(at.Head[0], mul(norm(sub(at.Head[1], at.Head[0])), K * len(sub(M.bind.head_end, M.bind.Head))));

    for (const S of ['Left', 'Right']) {
      const s = sides[S], sg = S === 'Left' ? 1 : -1;
      const wide = (q, w) => front ? P(q) : P(q, -face * sg * w);
      const shoulder = front ? P(J[s + 'Sh']) : wide(sh, 15);
      const hipJ = front ? P(J[s + 'Hip']) : wide(hip, 9);
      const elbow = wide(J[s + 'Elbow'], 16), grip = wide(J[s + 'Hand'], 14);
      // the model's wrist sits just short of the grip, so her palm lands on the weight or handle
      const hand = sub(grip, mul(norm(sub(grip, elbow)), 9));
      const knee = wide(J[s + 'Knee'], 9), ankle = wide(J[s + 'Ankle'], 9);
      const toe = front ? add(ankle, [sg * 3, -6, 11]) : wide(J[s + 'Toe'], 9);
      const clav = mix(neck, shoulder, 0.25);
      at[S + 'Shoulder'] = [clav, shoulder];
      at[S + 'Arm'] = [shoulder, elbow]; at[S + 'ForeArm'] = [elbow, hand];
      at[S + 'Hand'] = [hand, add(hand, mul(norm(sub(hand, elbow)), 9))];
      at[S + 'UpLeg'] = [hipJ, knee]; at[S + 'Leg'] = [knee, ankle];
      at[S + 'Foot'] = [ankle, toe];
      at[S + 'ToeBase'] = [toe, add(toe, mul(norm(sub(toe, ankle)), 5))];
      Object.assign(end, { [S + 'Shoulder']: S + 'Arm', [S + 'Arm']: S + 'ForeArm', [S + 'ForeArm']: S + 'Hand', [S + 'UpLeg']: S + 'Leg', [S + 'Leg']: S + 'Foot', [S + 'Foot']: S + 'ToeBase' });
    }

    M.joints.forEach((name, i) => {
      if (!at[name]) { mats.set([K, 0, 0, 0, 0, K, 0, 0, 0, 0, K, 0, 0, 0, 0, 1], i * 16); return; }
      let b = end[name];
      // hands and toes have no child joint: continue the parent bone's direction
      if (!b) {
        const parent = name.replace('Hand', 'ForeArm').replace('ToeBase', 'Foot');
        b = add(M.bind[name], mul(norm(sub(M.bind[name], M.bind[parent])), len(sub(at[name][1], at[name][0])) / K));
      }
      place(i, name, name, b, at[name][0], at[name][1], lat, front);
    });

    // the two marker bones at the top and front of the head move with the head
    const h = M.joints.indexOf('Head') * 16;
    ['head_end', 'headfront'].forEach(n => { const i = M.joints.indexOf(n); if (i >= 0) mats.copyWithin(i * 16, h, h + 16); });

    // blue tint on the muscles the exercise works
    hi.fill(0);
    const has = (k, s) => hl.includes(k) || hl.includes(s + '.' + k);
    const set = (n, a) => { const i = M.joints.indexOf(n); if (i >= 0) hi[i] = a; };
    if (has('torso')) ['Spine02', 'Spine01', 'Spine'].forEach(n => set(n, 1));
    if (has('glute')) set('Hips', 1);
    for (const S of ['Left', 'Right']) {
      const s = sides[S];
      if (has('ua', s) && !has('delt', s)) set(S + 'Arm', 1);
      if (has('fa', s)) set(S + 'ForeArm', 1);
      if (has('th', s)) set(S + 'UpLeg', 1);
      if (has('sh', s)) set(S + 'Leg', 1);
    }
  }

  function draw(ex, J, p, opt) {
    const s = opt.scale;
    if (cv.width !== 300 * s) { cv.width = 300 * s; cv.height = 228 * s; }
    skeleton(ex, J, p, opt.flat ? [] : ex.hl || []);
    gl.viewport(0, 0, cv.width, cv.height);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.uniformMatrix4fv(U.bones, false, mats);
    gl.uniform1fv(U.hi, hi);
    gl.uniform1f(U.don, !opt.flat && (ex.hl || []).includes('delt') ? 1 : 0);
    gl.uniform4fv(U.flat, opt.flat ? [...opt.flat, 1] : [0, 0, 0, 0]);
    gl.drawElements(gl.TRIANGLES, M.ni, gl.UNSIGNED_SHORT, 0);
    return cv;
  }

  function setup(buf, img) {
    const n = new DataView(buf).getUint32(0, true);
    M = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 4, n)));
    cv = document.createElement('canvas'); cv.width = 600; cv.height = 456;
    gl = cv.getContext('webgl', { premultipliedAlpha: true, antialias: true });
    if (!gl) throw new Error('no webgl');
    cv.addEventListener('webglcontextlost', e => e.preventDefault());
    cv.addEventListener('webglcontextrestored', () => setup(buf, img));
    const J = M.joints.length;
    const sh = (type, src) => { const o = gl.createShader(type); gl.shaderSource(o, src); gl.compileShader(o); if (!gl.getShaderParameter(o, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(o)); return o; };
    const pr = gl.createProgram();
    gl.attachShader(pr, sh(gl.VERTEX_SHADER, `attribute vec3 pos,nor; attribute vec2 uv; attribute vec4 ji,jw;
      uniform mat4 bones[${J}]; uniform float hi[${J}]; uniform vec3 dl,dr; uniform float don; varying vec2 t; varying vec3 n; varying float h;
      void main(){ mat4 m=jw.x*bones[int(ji.x)]+jw.y*bones[int(ji.y)]+jw.z*bones[int(ji.z)]+jw.w*bones[int(ji.w)];
        vec4 q=m*vec4(pos,1.); n=mat3(m)*nor; t=uv;
        h=jw.x*hi[int(ji.x)]+jw.y*hi[int(ji.y)]+jw.z*hi[int(ji.z)]+jw.w*hi[int(ji.w)];
        h=max(h, don*(1.-smoothstep(.065,.125,min(distance(pos,dl),distance(pos,dr)))));
        gl_Position=vec4(q.x/150.-1., 1.+(q.y-16.)/114., -q.z/400., 1.); }`));
    gl.attachShader(pr, sh(gl.FRAGMENT_SHADER, `precision mediump float; uniform sampler2D tex; uniform vec4 flat_;
      varying vec2 t; varying vec3 n; varying float h;
      void main(){ if(flat_.a>0.){ gl_FragColor=flat_; return; }
        vec3 nn=normalize(n); if(!gl_FrontFacing) nn=-nn;
        float key=max(dot(nn,normalize(vec3(-.35,.55,.75))),0.), sky=.5+.5*nn.y, rim=pow(1.-clamp(abs(nn.z),0.,1.),3.);
        float l=.66+.16*sky+.34*key;
        vec3 c=texture2D(tex,t,-.4).rgb; c=mix(vec3(dot(c,vec3(.299,.587,.114))),c,1.06);
        c=c*l+vec3(1.,.9,.75)*rim*.13;
        c=mix(c, vec3(.12,.68,1.)*(l+.08), clamp(h,0.,1.)*.55);
        gl_FragColor=vec4(c,1.); }`));
    gl.linkProgram(pr);
    if (!gl.getProgramParameter(pr, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(pr));
    gl.useProgram(pr);
    let off = 4 + n;
    const read = (Type, count) => { const a = new Type(buf, off, count); off += Math.ceil(a.byteLength / 4) * 4; return a; };
    const attr = (name, data, size, type, normalized) => { const b = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, b); gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW); const l = gl.getAttribLocation(pr, name); gl.enableVertexAttribArray(l); gl.vertexAttribPointer(l, size, type, normalized, 0, 0); };
    attr('pos', read(Float32Array, M.nv * 3), 3, gl.FLOAT, false);
    attr('nor', read(Int8Array, M.nv * 3), 3, gl.BYTE, true);
    attr('uv', read(Uint16Array, M.nv * 2), 2, gl.UNSIGNED_SHORT, true);
    attr('ji', read(Uint8Array, M.nv * 4), 4, gl.UNSIGNED_BYTE, false);
    attr('jw', read(Uint8Array, M.nv * 4), 4, gl.UNSIGNED_BYTE, true);
    const ib = gl.createBuffer(); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ib); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, read(Uint16Array, M.ni), gl.STATIC_DRAW);
    gl.bindTexture(gl.TEXTURE_2D, gl.createTexture());
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB, gl.RGB, gl.UNSIGNED_BYTE, img);
    gl.generateMipmap(gl.TEXTURE_2D);
    const af = gl.getExtension('EXT_texture_filter_anisotropic');
    if (af) gl.texParameterf(gl.TEXTURE_2D, af.TEXTURE_MAX_ANISOTROPY_EXT, 8);
    U = { don: gl.getUniformLocation(pr, 'don'), bones: gl.getUniformLocation(pr, 'bones[0]'), hi: gl.getUniformLocation(pr, 'hi[0]'), flat: gl.getUniformLocation(pr, 'flat_') };
    mats = new Float32Array(J * 16); hi = new Float32Array(J);
    for (const [n, side, x] of [['dl', 'Left', 0.025], ['dr', 'Right', -0.025]]) { const q = M.bind[side + 'Arm']; gl.uniform3f(gl.getUniformLocation(pr, n), q[0] + x, q[1] - 0.01, q[2]); }
    gl.enable(gl.DEPTH_TEST); gl.clearColor(0, 0, 0, 0);
  }

  async function load() {
    const img = new Image(); img.src = 'athlete.jpg';
    const [buf] = await Promise.all([fetch('athlete.bin').then(r => { if (!r.ok) throw new Error(r.status); return r.arrayBuffer(); }), img.decode()]);
    setup(buf, img);
  }

  window.Athlete = { load, draw };
})();
