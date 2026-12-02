import {
  AmbientLight, BoxGeometry, Color, DirectionalLight, EdgesGeometry, Group, LineBasicMaterial,
  LineSegments, Mesh, MeshStandardMaterial, OrbitControls, OrthographicCamera, Scene,
  Vector3, WebGLRenderer,
} from './vendor/three-display.js';

export function mountFloorplan3D(host, model) {
  const scene = new Scene();
  scene.background = new Color('#e6edf4');
  const camera = new OrthographicCamera(-5, 5, 5, -5, 0.05, 5000);
  const renderer = new WebGLRenderer({antialias: true, alpha: false});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.75));
  renderer.domElement.setAttribute('aria-label', model.label + ' 3D 지도');
  renderer.domElement.setAttribute('role', 'img');

  const viewport = document.createElement('div');
  viewport.className = 'floorplan-3d-viewport';
  viewport.append(renderer.domElement);

  const actions = document.createElement('div');
  actions.className = 'floorplan-3d-buttons';
  const [x0, z0, x1, z1] = model.floor;
  const center = new Vector3((x0+x1)/2, model.height_m * .25, (z0+z1)/2);
  const extent = Math.max(x1-x0, z1-z0, model.height_m);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enablePan = false;
  controls.maxPolarAngle = Math.PI * .47;
  controls.minZoom = .65;
  controls.maxZoom = 4;
  controls.target.copy(center);
  camera.position.copy(center).add(new Vector3(extent, extent * 1.15, extent * 1.3));
  controls.update();
  controls.saveState();

  const world = new Group();
  const wall = new MeshStandardMaterial({color: '#f5f3ef', roughness: .85});
  const floor = new MeshStandardMaterial({color: model.basis === 'slam' ? '#acc3d5' : '#c5c4b9', roughness: .92});
  const edges = new LineBasicMaterial({color: '#50657b', transparent: true, opacity: .48});
  function box(length, height, width, x, y, z, angle, material) {
    const geometry = new BoxGeometry(length, height, width);
    const mesh = new Mesh(geometry, material);
    mesh.position.set(x, y, z);
    mesh.rotation.y = angle;
    mesh.add(new LineSegments(new EdgesGeometry(geometry), edges));
    world.add(mesh);
  }
  box(x1-x0, .06, z1-z0, center.x, -.03, center.z, 0, floor);
  for (const [ax, az, bx, bz] of model.walls) {
    const dx = bx-ax, dz = bz-az;
    box(Math.hypot(dx, dz), model.height_m, .10, (ax+bx)/2,
      model.height_m/2, (az+bz)/2, -Math.atan2(dz, dx), wall);
  }
  scene.add(world, new AmbientLight('#e5efff', 2.1));
  const sun = new DirectionalLight('#fff1df', 2.3);
  sun.position.set(center.x-extent, extent*2, center.z+extent);
  scene.add(sun);

  function render() { renderer.render(scene, camera); }
  function move(angle) {
    const offset = camera.position.clone().sub(center);
    offset.applyAxisAngle(new Vector3(0, 1, 0), angle);
    camera.position.copy(center).add(offset);
    controls.update();
    render();
  }
  function zoom(factor) {
    camera.zoom = Math.max(controls.minZoom, Math.min(controls.maxZoom, camera.zoom * factor));
    camera.updateProjectionMatrix();
    render();
  }
  for (const [label, act] of [['왼쪽 회전', () => move(.28)], ['오른쪽 회전', () => move(-.28)],
    ['확대', () => zoom(1.25)], ['축소', () => zoom(.8)], ['초기 시점', () => { controls.reset(); render(); }]]) {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = label;
    b.addEventListener('click', act);
    actions.append(b);
  }

  host.replaceChildren(viewport, actions);
  function resize() {
    const width = viewport.clientWidth, height = viewport.clientHeight;
    if (!width || !height) return;
    const halfHeight = extent * .62 * Math.max(1, height / width);
    const halfWidth = halfHeight * width / height;
    Object.assign(camera, {left: -halfWidth, right: halfWidth, top: halfHeight, bottom: -halfHeight});
    camera.updateProjectionMatrix();
    renderer.setSize(width, height);
    render();
  }
  const observer = new ResizeObserver(resize);
  observer.observe(viewport);
  controls.addEventListener('change', render);
  resize();

  return () => {
    observer.disconnect();
    controls.dispose();
    world.traverse(o => o.geometry?.dispose());
    wall.dispose();
    floor.dispose();
    edges.dispose();
    renderer.dispose();
    renderer.forceContextLoss();
    host.replaceChildren();
  };
}
