import * as THREE from "https://cdn.jsdelivr.net/npm/three@0.180.0/build/three.module.js";

function boxMaterial() {
  const material = new THREE.MeshLambertMaterial({ color: 0xb2b3af });
  material.onBeforeCompile = shader => {
    shader.vertexShader = `varying vec3 labPoint;
varying vec3 labNormal;
${shader.vertexShader}`.replace("#include <begin_vertex>", `#include <begin_vertex>
labPoint = position;
labNormal = abs(normal);`);
    shader.fragmentShader = `varying vec3 labPoint;
varying vec3 labNormal;
float gridLine(vec2 p) {
  vec2 line = abs(fract(p + .5) - .5) / max(fwidth(p), vec2(.0001));
  float fade = 1. - smoothstep(.16, .55, max(fwidth(p.x), fwidth(p.y)));
  return (1. - smoothstep(0., 1., min(line.x, line.y))) * fade;
}
${shader.fragmentShader}`.replace("#include <color_fragment>", `#include <color_fragment>
vec2 grid = labNormal.y > .5 ? labPoint.xz : (labNormal.x > .5 ? labPoint.zy : labPoint.xy);
diffuseColor.rgb *= 1. - .18 * gridLine(grid * 10.) - .15 * gridLine(grid * 2.);`);
  };
  return material;
}

function skeletonMesh(config, buffer) {
  const { vertices, indices } = config.mesh;
  if (buffer.byteLength !== 48 * vertices + 2 * indices) throw new Error("Formato de malla incorrecto");
  const geometry = new THREE.BufferGeometry();
  let offset = 0;
  for (const [name, size, type] of [
    ["position", 3, Float32Array], ["normal", 3, Float32Array],
    ["skinWeight", 4, Float32Array], ["skinIndex", 4, Uint16Array],
  ]) {
    geometry.setAttribute(name, new THREE.BufferAttribute(new type(buffer, offset, size * vertices), size));
    offset += type.BYTES_PER_ELEMENT * size * vertices;
  }
  geometry.setIndex(new THREE.BufferAttribute(new Uint16Array(buffer, offset, indices), 1));
  const bones = config.skeleton.names.map(() => new THREE.Bone());
  // Match skin.py exactly: R_bind^T and -R_bind^T · t_bind. The worker
  // sends world-space bone matrices, so no JS hierarchy or scale conversion.
  const inverses = config.skeleton.rest_r.map((r, i) => {
    const t = config.skeleton.rest_t[i];
    const dot = j => -(r[0][j] * t[0] + r[1][j] * t[1] + r[2][j] * t[2]);
    return new THREE.Matrix4().set(
      r[0][0], r[1][0], r[2][0], dot(0),
      r[0][1], r[1][1], r[2][1], dot(1),
      r[0][2], r[1][2], r[2][2], dot(2), 0, 0, 0, 1);
  });
  const cat = new THREE.SkinnedMesh(geometry,
    new THREE.MeshLambertMaterial({ color: 0x393c3c, side: THREE.DoubleSide }));
  cat.bind(new THREE.Skeleton(bones, inverses), new THREE.Matrix4());
  cat.frustumCulled = false; // world-space pose; the undeformed bounds are at the origin
  return cat;
}

export function createScene(canvas, config, mesh) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: "low-power" });
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xc2c4c2);
  scene.fog = new THREE.FogExp2(0xc2c4c2, .105);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x777a7e, 2.0));
  const sun = new THREE.DirectionalLight(0xffffff, 2.25);
  sun.position.set(-3, 6, 1);
  scene.add(sun);

  const material = boxMaterial();
  for (const { center, half, rotation: r } of config.boxes) {
    const box = new THREE.Mesh(new THREE.BoxGeometry(...half.map(h => h * 2)), material);
    box.matrix.set(r[0], r[1], r[2], center[0], r[3], r[4], r[5], center[1],
      r[6], r[7], r[8], center[2], 0, 0, 0, 1);
    box.matrixAutoUpdate = false;
    scene.add(box);
  }

  const cat = skeletonMesh(config, mesh);
  scene.add(cat);
  const marks = Array.from({ length: 4 }, () => {
    const mark = new THREE.Mesh(new THREE.SphereGeometry(.018, 8, 6),
      new THREE.MeshBasicMaterial({ color: 0x224e61, depthTest: false }));
    mark.visible = false;
    mark.renderOrder = 2;
    scene.add(mark);
    return mark;
  });
  const line = new THREE.Line(
    new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(new Float32Array(25 * 3), 3)),
    new THREE.LineBasicMaterial({ color: 0x224e61, depthTest: false }));
  line.visible = false;
  line.frustumCulled = false;
  line.renderOrder = 2;
  scene.add(line);
  const camera = new THREE.PerspectiveCamera(43, 1, .05, 65);
  const target = new THREE.Vector3(), follow = new THREE.Vector3();
  let yaw = -2.56, pitch = .38, distance = 2.65, previousWidth = 0, previousHeight = 0;

  return {
    pose(data, { position, contacts, arc }, snapCamera) {
      cat.skeleton.bones.forEach((bone, i) => {
        const j = i * 12;
        bone.matrixWorld.set(
          data[j], data[j + 1], data[j + 2], data[j + 9],
          data[j + 3], data[j + 4], data[j + 5], data[j + 10],
          data[j + 6], data[j + 7], data[j + 8], data[j + 11], 0, 0, 0, 1);
      });
      follow.set(position[0], position[1] + .22, position[2] + .27);
      if (snapCamera) target.copy(follow);
      marks.forEach((mark, i) => {
        mark.visible = i < contacts.length;
        if (mark.visible) mark.position.set(...contacts[i]);
      });
      line.visible = arc.length > 1;
      if (line.visible) {
        arc.forEach((point, i) => line.geometry.attributes.position.setXYZ(i, ...point));
        line.geometry.attributes.position.needsUpdate = true;
        line.geometry.setDrawRange(0, arc.length);
      }
    },
    rotate(dx, dy) {
      yaw -= dx * .007;
      pitch = THREE.MathUtils.clamp(pitch + dy * .005, .15, 1.25);
    },
    zoom(delta) {
      distance = THREE.MathUtils.clamp(distance * Math.exp(delta * .001), 1.55, 7);
    },
    basis() {
      const x = -Math.sin(yaw), z = -Math.cos(yaw);
      return { forward: [x, z], right: [-z, x] };
    },
    draw(elapsed) {
      const w = canvas.clientWidth, h = canvas.clientHeight;
      if (!w || !h) return;
      if (w !== previousWidth || h !== previousHeight) {
        renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.25, 960 / w));
        renderer.setSize(w, h, false);
        camera.aspect = w / h;
        camera.updateProjectionMatrix();
        previousWidth = w;
        previousHeight = h;
      }
      target.lerp(follow, 1 - Math.exp(-elapsed * 8));
      const d = distance * Math.cos(pitch);
      camera.position.set(target.x + Math.sin(yaw) * d, target.y + Math.sin(pitch) * distance,
        target.z + Math.cos(yaw) * d);
      camera.lookAt(target);
      renderer.render(scene, camera);
    },
    dispose() {
      const geometries = new Set(), materials = new Set();
      scene.traverse(object => {
        if (object.geometry) geometries.add(object.geometry);
        if (object.material) materials.add(object.material);
      });
      geometries.forEach(geometry => geometry.dispose());
      materials.forEach(material => material.dispose());
      cat.skeleton.dispose();
      renderer.dispose();
    },
  };
}
