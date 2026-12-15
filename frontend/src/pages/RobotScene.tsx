import { useEffect, useRef, useState } from 'react'
import {
  AxesHelper, BoxGeometry, Color, DirectionalLight, GridHelper, Group, HemisphereLight, Mesh,
  MeshStandardMaterial, PerspectiveCamera, Scene, SphereGeometry, SRGBColorSpace, Vector3, WebGLRenderer,
  type BufferGeometry, type Material,
} from 'three'
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import modelUrl from '../assets/m0609/visual.glb?url'
import { forward, homeJoints, type JointAngles } from '../domain/m0609'

function addGripper(link: Group) {
  const steel = new MeshStandardMaterial({ color: '#253349', metalness: .36, roughness: .42 })
  const rubber = new MeshStandardMaterial({ color: '#798ca0', roughness: .65 })
  const accent = new MeshStandardMaterial({ color: '#09adbb', metalness: .24, roughness: .4 })
  function part(size: [number, number, number], x: number, z: number, material: Material) {
    const mesh = new Mesh(new BoxGeometry(...size), material)
    mesh.position.set(x, 0, z)
    link.add(mesh)
  }
  part([.074, .055, .038], 0, .019, steel)
  part([.108, .046, .048], 0, .061, steel)
  part([.118, .043, .012], 0, .081, accent)
  return [-1, 1].map(sign => {
    const finger = new Group()
    link.add(finger)
    for (const [size, x, z, material] of [
      [[.018, .022, .052], .042, .11, steel],
      [[.018, .023, .026], .031, .143, rubber],
    ] as const) {
      const mesh = new Mesh(new BoxGeometry(...size), material)
      mesh.position.set(sign * x, 0, z)
      finger.add(mesh)
    }
    return finger
  })
}

function disposeMeshes(scene: Group | Scene) {
  const geometries = new Set<BufferGeometry>()
  const materials = new Set<Material>()
  scene.traverse(object => {
    if ('geometry' in object) geometries.add(object.geometry as BufferGeometry)
    if ('material' in object) {
      const objectMaterials = Array.isArray(object.material) ? object.material as Material[] : [object.material as Material]
      objectMaterials.forEach(material => materials.add(material))
    }
  })
  geometries.forEach(geometry => geometry.dispose())
  materials.forEach(material => material.dispose())
}

export function RobotScene({ joints, resetKey, fingerAngle, label = 'M0609 가상 로봇과 두 손가락 그리퍼' }: {
  joints: JointAngles; resetKey: number; fingerAngle?: number | null; label?: string
}) {
  const viewport = useRef<HTMLDivElement>(null)
  const jointsRef = useRef(joints)
  const fingerRef = useRef(fingerAngle)
  const resetView = useRef<() => void>(() => {})
  const [status, setStatus] = useState<'loading' | 'ready' | 'fallback'>('loading')

  useEffect(() => { jointsRef.current = joints }, [joints])
  useEffect(() => { fingerRef.current = fingerAngle }, [fingerAngle])
  useEffect(() => resetView.current(), [resetKey])

  useEffect(() => {
    const element = viewport.current
    if (!element) return
    let renderer: WebGLRenderer
    try {
      renderer = new WebGLRenderer({ antialias: true, alpha: true })
    } catch {
      setStatus('fallback')
      return
    }
    renderer.outputColorSpace = SRGBColorSpace
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    renderer.setClearColor(new Color('#111e30'), 0)
    element.insertBefore(renderer.domElement, element.firstChild)

    const scene = new Scene()
    const camera = new PerspectiveCamera(36, 1, .05, 20)
    camera.up.set(0, 0, 1)
    const orbit = new OrbitControls(camera, renderer.domElement)
    orbit.enableDamping = true
    orbit.minDistance = .85
    orbit.maxDistance = 4
    orbit.maxPolarAngle = Math.PI * .52
    resetView.current = () => {
      camera.position.set(1.13, 1.08, .87)
      orbit.target.set(.10, .08, .30)
      orbit.update()
    }
    resetView.current()

    scene.add(new HemisphereLight('#e1eeff', '#273750', 2.4))
    const main = new DirectionalLight('#fff5ea', 2.6)
    main.position.set(1.2, 1, 2)
    const edge = new DirectionalLight('#74a7ff', 1.35)
    edge.position.set(-1, -.8, 1.4)
    scene.add(main, edge)
    const floor = new GridHelper(2.55, 24, '#6b86a4', '#aabfd6')
    floor.rotation.x = Math.PI / 2
    floor.position.z = -.047
    scene.add(floor)
    const baseAxes = new AxesHelper(.24)
    baseAxes.position.set(-.29, -.38, -.04)
    scene.add(baseAxes)

    const base = new Group()
    const links = homeJoints.map(() => new Group())
    scene.add(base, ...links)
    const [leftFinger, rightFinger] = addGripper(links[5])
    const tool = new Group()
    tool.add(new AxesHelper(.12))
    const tcp = new Mesh(
      new SphereGeometry(.011, 12, 8),
      new MeshStandardMaterial({ color: '#69eddf', emissive: '#23a898', emissiveIntensity: 1.3 }),
    )
    tool.add(tcp)
    scene.add(tool)

    const resize = new ResizeObserver(() => {
      if (!element.clientWidth || !element.clientHeight) return
      renderer.setSize(element.clientWidth, element.clientHeight)
      camera.aspect = element.clientWidth / element.clientHeight
      camera.updateProjectionMatrix()
    })
    resize.observe(element)

    let disposed = false
    void new GLTFLoader().loadAsync(modelUrl).then(({ scene: model }) => {
      if (disposed) {
        disposeMeshes(model)
        return
      }
      for (const child of [...model.children]) {
        const match = /^m0609_([0-6])_[0-9]$/.exec(child.name)
        if (!match) continue
        const index = Number(match[1])
        ;(index === 0 ? base : links[index - 1]).add(child)
      }
      disposeMeshes(model)
      setStatus('ready')
    }).catch(() => { if (!disposed) setStatus('fallback') })

    renderer.setAnimationLoop(() => {
      const frame = forward(jointsRef.current)
      frame.links.forEach((link, index) => {
        links[index].position.copy(link.point)
        links[index].quaternion.copy(link.orientation)
      })
      tool.position.copy(frame.tcp.point)
      tool.quaternion.copy(frame.tcp.orientation)
      const offset = (fingerRef.current ?? 0) * .018
      leftFinger.position.x = offset
      rightFinger.position.x = -offset
      orbit.update()
      renderer.render(scene, camera)
    })
    return () => {
      disposed = true
      resetView.current = () => {}
      resize.disconnect()
      renderer.setAnimationLoop(null)
      orbit.dispose()
      disposeMeshes(scene)
      renderer.dispose()
      renderer.domElement.remove()
    }
  }, [])

  const arm = status === 'fallback' ? forward(joints) : null
  const fallbackPoints = arm ? [new Vector3(), ...arm.points, arm.tcp.point].map(point => [
    235 + (point.x - point.y) * 140, 280 - point.z * 240 + (point.x + point.y) * 52,
  ]) : []

  return <div ref={viewport} className={'robot-canvas ' + status} role="img"
    aria-label={label} data-model={status}>
    {status === 'loading' && <p className="robot-canvas-note">M0609 모델을 불러오는 중</p>}
    {status === 'fallback' && <>
      <svg viewBox="0 0 470 330" aria-hidden="true">
        <path d="M86 282 232 215 388 278 237 320Z" fill="#162841" stroke="#40597a" />
        <polyline points={fallbackPoints.map(p => p.join(',')).join(' ')} fill="none" stroke="#35619a" strokeWidth="15" strokeLinejoin="round" />
        {fallbackPoints.map(([x, y], i) => <circle key={i} cx={x} cy={y} r={i === fallbackPoints.length - 1 ? 5 : 9} fill={i === fallbackPoints.length - 1 ? '#46d6c8' : '#739ad0'} />)}
      </svg>
      <p className="robot-canvas-note">3D 렌더링을 사용할 수 없어 로봇 자세를 선으로 표시해요.</p>
    </>}
  </div>
}

