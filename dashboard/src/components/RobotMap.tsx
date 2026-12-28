
import { useCallback, useEffect, useRef, useState, type MouseEvent } from 'react'
import './RobotMap.css'

type NodeInfo = {
    node_id: string
    current_status: string
    map_id?: string | null
    map_x?: number | null
    map_y?: number | null
    map_frame?: string | null
}

type MapData =
    | {
        available: false
        status: string
    }
    | {
        available: true
        map_id: string
        frame_id: string
        width: number
        height: number
        resolution: number
        origin: [number, number, number]
        updated_at: string
        source: string
        image_url: string
    }

type RobotPose = {
    frame_id: string
    x: number
    y: number
    yaw: number
    pose_source: string
}

type RobotObstacles = {
    status: 'fresh' | 'stale' | 'unavailable'
    frame_id: string | null
    source: string | null
    last_scan_at: string | null
    age_seconds: number | null
    point_count: number
    points: [number, number][]
}

type RobotCommandSummary = {
    command_id: string | null
    command_type: string | null
    status: string | null
    detail: string | null
    clearance_m: number | null
    edge_state: string | null
    edge_id: string | null
    waypoint_index: number | null
    waypoint_total: number | null
    missed_waypoints: number[] | null
    updated_at: string | null
}

type RobotControlMode = 'AUTO_NODE_NAV' | 'MANUAL_WASD'

type RobotControlState = {
    control_mode?: RobotControlMode
    estop_active: boolean
    estop_reason: string | null
    estop_updated_at: string | null
    last_command: RobotCommandSummary | null
}

type RobotCollisionState = {
    monitor_active: boolean
    blocked: boolean
    active: boolean
    action: string
    action_type: number
    polygon_name: string
    mode: string
    last_event_at: string | null
    stale: boolean
}

type RobotLiveState = {
    robot_id: string
    connection_status: 'ONLINE' | 'OFFLINE' | 'UNKNOWN'
    raw_connection_state: string
    is_online: boolean
    is_simulated: boolean
    tf_status: string | null
    last_status_at: string | null
    status_age_seconds: number | null
    last_heartbeat_at: string | null
    heartbeat_age_seconds: number | null
    pose_status: 'fresh' | 'stale' | 'unavailable'
    pose_fresh: boolean
    pose_reason: string
    last_pose_at: string | null
    pose_age_seconds: number | null
    tf_age_seconds: number | null
    pose: RobotPose | null
    obstacles?: RobotObstacles
    collision?: RobotCollisionState
    control?: RobotControlState
}

type Props = {
    nodes: NodeInfo[]
    robotId?: string
    canControl?: boolean
}

// Physical FIRE-SCOUT robot dimensions (meters): 30 cm length x 26 cm width x 10 cm height
const ROBOT_LENGTH_M = 0.30
const ROBOT_WIDTH_M = 0.26
const ROBOT_HEIGHT_M = 0.10

type SurroundingDistances = {
    front: number | null
    left: number | null
    right: number | null
    back: number | null
    nearest: number | null
}

function computeSurroundingDistances(
    pose: RobotPose,
    points: [number, number][]
): SurroundingDistances {
    let front: number | null = null
    let left: number | null = null
    let right: number | null = null
    let back: number | null = null
    let nearest: number | null = null

    const c = Math.cos(pose.yaw)
    const s = Math.sin(pose.yaw)

    for (const [mx, my] of points) {
        if (!Number.isFinite(mx) || !Number.isFinite(my)) continue
        const dx = mx - pose.x
        const dy = my - pose.y
        const dist = Math.hypot(dx, dy)
        if (!Number.isFinite(dist) || dist < 0.05) continue

        // Project world delta into robot local frame (+X forward, +Y left)
        const rx = c * dx + s * dy
        const ry = -s * dx + c * dy
        const relAngle = Math.atan2(ry, rx) // [-pi, pi]

        if (nearest == null || dist < nearest) nearest = dist
        if (Math.abs(relAngle) <= Math.PI / 4) {
            if (front == null || dist < front) front = dist
        } else if (relAngle > Math.PI / 4 && relAngle <= (3 * Math.PI) / 4) {
            if (left == null || dist < left) left = dist
        } else if (relAngle < -Math.PI / 4 && relAngle >= (-3 * Math.PI) / 4) {
            if (right == null || dist < right) right = dist
        } else {
            if (back == null || dist < back) back = dist
        }
    }

    return { front, left, right, back, nearest }
}

function worldToPixel(
    x: number,
    y: number,
    origin: [number, number, number],
    resolution: number,
    height: number
) {
    const dx = x - origin[0]
    const dy = y - origin[1]
    const yaw = origin[2]

    const c = Math.cos(yaw)
    const s = Math.sin(yaw)

    const localX = c * dx + s * dy
    const localY = -s * dx + c * dy

    return {
        x: localX / resolution,
        y: height - localY / resolution
    }
}

function pixelToWorld(
    px: number,
    py: number,
    origin: [number, number, number],
    resolution: number,
    height: number
) {
    const localX = px * resolution
    const localY = (height - py) * resolution
    const yaw = origin[2]

    const c = Math.cos(yaw)
    const s = Math.sin(yaw)

    return {
        x: origin[0] + c * localX - s * localY,
        y: origin[1] + s * localX + c * localY
    }
}

function worldYawToSvgDeg(yaw: number, originYaw: number): number {
    // ROS map frame is +X right, +Y up (CCW yaw); SVG is +X right, +Y down (CW deg).
    const localYaw = yaw - originYaw
    return (-localYaw * 180) / Math.PI
}

function formatAge(seconds: number | null | undefined): string {
    if (seconds == null || !Number.isFinite(seconds)) {
        return 'No data'
    }

    if (seconds < 0) {
        return '0.0s ago'
    }

    if (seconds < 60) {
        return `${seconds.toFixed(1)}s ago`
    }

    if (seconds < 3600) {
        const mins = Math.floor(seconds / 60)
        const secs = Math.floor(seconds % 60)
        return `${mins}m ${secs}s ago`
    }

    if (seconds < 86400) {
        const hrs = Math.floor(seconds / 3600)
        const mins = Math.floor((seconds % 3600) / 60)
        return `${hrs}h ${mins}m ago`
    }

    const days = Math.floor(seconds / 86400)
    const hrs = Math.floor((seconds % 86400) / 3600)
    return `${days}d ${hrs}h ago`
}

function formatPoseReason(reason: string): string {
    switch (reason) {
        case 'ok':
            return 'Live TF2 pose'
        case 'robot_offline':
            return 'Robot offline'
        case 'tf_unavailable':
            return 'TF unavailable'
        case 'pose_expired':
            return 'Pose timeout'
        case 'tf_age_exceeded':
            return 'TF age exceeded'
        case 'no_pose_data':
            return 'No pose recorded'
        default:
            return reason
    }
}

const CODE_TO_WASD: Record<string, string> = {
    KeyW: 'W',
    KeyA: 'A',
    KeyS: 'S',
    KeyD: 'D'
}

function extractWasdKey(e: KeyboardEvent): string | null {
    if (e.code && CODE_TO_WASD[e.code]) {
        return CODE_TO_WASD[e.code]
    }
    const upper = e.key.toUpperCase()
    return ['W', 'A', 'S', 'D'].includes(upper) ? upper : null
}

export default function RobotMap({
    nodes,
    robotId = 'robot01',
    canControl = true
}: Props) {
    const [map, setMap] = useState<MapData | null>(null)
    const [loading, setLoading] = useState(true)
    const [error, setError] = useState('')
    const [zoom, setZoom] = useState(100)

    const [robot, setRobot] = useState<RobotLiveState | null>(null)
    const [robotLoading, setRobotLoading] = useState(true)
    const [robotError, setRobotError] = useState('')
    const [showObstacles, setShowObstacles] = useState(true)

    const [pickGoalMode, setPickGoalMode] = useState(false)
    const [pickInitialPoseMode, setPickInitialPoseMode] = useState(false)
    const [pickWaypointMode, setPickWaypointMode] = useState(false)
    const [placeNodeId, setPlaceNodeId] = useState('')
    const [placeNodeMode, setPlaceNodeMode] = useState(false)
    const [navNodeId, setNavNodeId] = useState('')
    const [standoffM, setStandoffM] = useState(0.8)
    const [speedScale, setSpeedScale] = useState(0.75)
    const [activeKeys, setActiveKeys] = useState<string[]>([])
    const activeKeysRef = useRef<Set<string>>(new Set())
    const pointerKeysRef = useRef<Set<string>>(new Set())
    const moveAbortRef = useRef<AbortController | null>(null)
    const teleopSessionRef = useRef<string>(
        `ui_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 8)}`
    )
    const teleopSeqRef = useRef<number>(0)
    const keepaliveTimerRef = useRef<number | null>(null)
    const backupStopTimerRef = useRef<number | null>(null)
    const [goalTarget, setGoalTarget] = useState<{
        x: number
        y: number
        yawDeg: number
    } | null>(null)
    const [initialPoseTarget, setInitialPoseTarget] = useState<{
        x: number
        y: number
        yawDeg: number
    } | null>(null)
    const [waypoints, setWaypoints] = useState<
        { x: number; y: number; yawDeg: number }[]
    >([])
    const [waypointLoops, setWaypointLoops] = useState(0)
    const [controlBusy, setControlBusy] = useState(false)
    const [controlMessage, setControlMessage] = useState('')
    const [controlError, setControlError] = useState('')

    const controlMode: RobotControlMode =
        robot?.control?.control_mode === 'MANUAL_WASD'
            ? 'MANUAL_WASD'
            : 'AUTO_NODE_NAV'

    useEffect(() => {
        let active = true

        async function loadMap() {
            try {
                const response = await fetch(
                    `/api/maps/current?t=${Date.now()}`,
                    { cache: 'no-store' }
                )

                if (!response.ok) {
                    throw new Error(`HTTP ${response.status}`)
                }

                const result = (await response.json()) as MapData

                if (!active) return

                setMap(result)
                setError('')
            } catch (err) {
                if (!active) return

                setError(String(err))
            } finally {
                if (active) setLoading(false)
            }
        }

        void loadMap()

        const timer = window.setInterval(() => {
            void loadMap()
        }, 3000)

        return () => {
            active = false
            window.clearInterval(timer)
        }
    }, [])

    useEffect(() => {
        let active = true

        async function loadRobot() {
            try {
                const response = await fetch(
                    `/api/robots/${encodeURIComponent(robotId)}?t=${Date.now()}`,
                    { cache: 'no-store' }
                )

                if (response.status === 404) {
                    if (!active) return
                    setRobot(null)
                    setRobotError('')
                    return
                }

                if (!response.ok) {
                    throw new Error(`HTTP ${response.status}`)
                }

                const result = (await response.json()) as RobotLiveState

                if (!active) return

                setRobot(result)
                setRobotError('')
            } catch (err) {
                if (!active) return

                setRobotError(String(err))
            } finally {
                if (active) setRobotLoading(false)
            }
        }

        void loadRobot()

        const pollMs = controlMode === 'MANUAL_WASD' ? 500 : 1500
        const timer = window.setInterval(() => {
            void loadRobot()
        }, pollMs)

        return () => {
            active = false
            window.clearInterval(timer)
        }
    }, [robotId, controlMode])

    const markers = map?.available
        ? nodes.flatMap((node) => {
            if (
                node.map_id !== map.map_id ||
                node.map_frame !== map.frame_id ||
                node.map_x == null ||
                node.map_y == null ||
                !Number.isFinite(node.map_x) ||
                !Number.isFinite(node.map_y)
            ) {
                return []
            }

            const pixel = worldToPixel(
                node.map_x,
                node.map_y,
                map.origin,
                map.resolution,
                map.height
            )

            if (
                pixel.x < 0 ||
                pixel.x > map.width ||
                pixel.y < 0 ||
                pixel.y > map.height
            ) {
                return []
            }

            return [{ node, ...pixel }]
        })
        : []

    // True physical metric scaling in map pixel units
    const resolution = map?.available && map.resolution > 0 ? map.resolution : 0.05
    const minMapDim = map?.available ? Math.min(map.width, map.height) : 100

    const robotLenPx = ROBOT_LENGTH_M / resolution
    const robotWidPx = ROBOT_WIDTH_M / resolution
    const markerRadius = Math.max(1.2, Math.min(5.0, 0.08 / resolution))
    const obstacleDotRadius = Math.max(0.35, Math.min(1.2, 0.025 / resolution))
    const labelFontSize = Math.max(2.2, Math.min(11, minMapDim * 0.042))
    const labelStrokeWidth = Math.max(0.3, labelFontSize * 0.14)

    const fitBaseWidthPx =
        map?.available && map.height > 0
            ? Math.max(120, Math.round(560 * (map.width / map.height)))
            : 800
    const canvasWidthStyle = `min(${zoom}%, ${Math.round((fitBaseWidthPx * zoom) / 100)}px)`

    const surrounding =
        robot?.pose &&
        robot.obstacles?.status === 'fresh' &&
        robot.obstacles.points.length > 0
            ? computeSurroundingDistances(robot.pose, robot.obstacles.points)
            : null

    const robotAlignment = (() => {
        if (!map?.available || !robot?.pose) {
            return null
        }

        const frameMatch = robot.pose.frame_id === map.frame_id
        const pixel = worldToPixel(
            robot.pose.x,
            robot.pose.y,
            map.origin,
            map.resolution,
            map.height
        )
        const inBounds =
            pixel.x >= 0 &&
            pixel.x <= map.width &&
            pixel.y >= 0 &&
            pixel.y <= map.height
        const svgAngleDeg = worldYawToSvgDeg(
            robot.pose.yaw,
            map.origin[2]
        )

        return {
            frameMatch,
            inBounds,
            pixel,
            svgAngleDeg
        }
    })()

    const isDemoMap = map?.available ? map.source === 'demo' : false

    // Show real robot marker on real ROS maps (fresh or stale) and on demo map only when live/fresh.
    const showRealRobotMarker = Boolean(
        map?.available &&
        robot?.pose &&
        robotAlignment &&
        robotAlignment.frameMatch &&
        robotAlignment.inBounds &&
        (!isDemoMap || robot.pose_status === 'fresh')
    )

    const showDemoRobotMarker = Boolean(
        map?.available &&
        isDemoMap &&
        !showRealRobotMarker
    )

    const obstaclePixels = (() => {
        if (
            !showObstacles ||
            !map?.available ||
            !robot?.obstacles ||
            robot.obstacles.status !== 'fresh' ||
            robot.obstacles.frame_id !== map.frame_id ||
            (isDemoMap && robot.pose_status !== 'fresh')
        ) {
            return []
        }

        const out: { x: number; y: number }[] = []
        for (const [mx, my] of robot.obstacles.points) {
            if (!Number.isFinite(mx) || !Number.isFinite(my)) continue
            const p = worldToPixel(
                mx,
                my,
                map.origin,
                map.resolution,
                map.height
            )
            if (
                p.x >= 0 &&
                p.x <= map.width &&
                p.y >= 0 &&
                p.y <= map.height
            ) {
                out.push(p)
            }
        }
        return out
    })()

    const connectionBadgeClass = !robot
        ? 'unknown'
        : robot.connection_status === 'ONLINE'
            ? 'online'
            : robot.connection_status === 'OFFLINE'
                ? 'offline'
                : 'unknown'

    const poseBadgeClass = !robot
        ? 'unavailable'
        : robot.pose_status

    const yawDeg = robot?.pose
        ? (robot.pose.yaw * 180) / Math.PI
        : null

    const estopActive = Boolean(robot?.control?.estop_active)
    const isManualMode = controlMode === 'MANUAL_WASD'
    const isAutoMode = controlMode === 'AUTO_NODE_NAV'
    const canDriveWasd = Boolean(
        canControl && isManualMode && robot?.is_online && !estopActive
    )
    const canDispatchGoal = Boolean(
        !controlBusy &&
        isAutoMode &&
        robot?.is_online &&
        robot?.pose_fresh &&
        !estopActive &&
        goalTarget
    )
    const canSendWaypoints = Boolean(
        !controlBusy &&
        isAutoMode &&
        robot?.is_online &&
        robot?.pose_fresh &&
        !estopActive &&
        waypoints.length > 0
    )
    const canApplyInitialPose = Boolean(
        !controlBusy &&
        robot?.is_online &&
        initialPoseTarget
    )

    const selectedNavNode = nodes.find(
        (n) => n.node_id === (navNodeId || nodes[0]?.node_id)
    )
    const selectedNavNodePlaced = Boolean(
        selectedNavNode &&
        selectedNavNode.map_x != null &&
        selectedNavNode.map_y != null &&
        Number.isFinite(selectedNavNode.map_x) &&
        Number.isFinite(selectedNavNode.map_y)
    )
    const canNavigateToNode = Boolean(
        !controlBusy &&
        isAutoMode &&
        robot?.is_online &&
        robot?.pose_fresh &&
        !estopActive &&
        selectedNavNode &&
        selectedNavNodePlaced
    )

    const clearKeepaliveTimer = useCallback(() => {
        if (keepaliveTimerRef.current !== null) {
            window.clearTimeout(keepaliveTimerRef.current)
            keepaliveTimerRef.current = null
        }
    }, [])

    const clearBackupStopTimer = useCallback(() => {
        if (backupStopTimerRef.current !== null) {
            window.clearTimeout(backupStopTimerRef.current)
            backupStopTimerRef.current = null
        }
    }, [])

    const sendTeleop = useCallback(
        async (keys: string[], stop = false, ttlMs = 180) => {
            const isStop = stop || keys.length === 0
            teleopSeqRef.current += 1
            const seq = teleopSeqRef.current
            const sessionId = teleopSessionRef.current

            // Abort any in-flight move request immediately so a late keepalive
            // cannot overwrite a release stop packet.
            if (moveAbortRef.current) {
                moveAbortRef.current.abort()
                moveAbortRef.current = null
            }

            let controller: AbortController | null = null
            if (!isStop) {
                controller = new AbortController()
                moveAbortRef.current = controller
            }

            try {
                const body = isStop
                    ? {
                        keys: [],
                        stop: true,
                        seq,
                        session_id: sessionId
                    }
                    : {
                        keys,
                        speed_scale: speedScale,
                        ttl_ms: ttlMs,
                        stop: false,
                        seq,
                        session_id: sessionId
                    }

                const response = await fetch(
                    `/api/robots/${encodeURIComponent(robotId)}/teleop`,
                    {
                        method: 'POST',
                        headers: { 'Content-Type': 'application/json' },
                        body: JSON.stringify(body),
                        cache: 'no-store',
                        keepalive: isStop,
                        signal: controller?.signal
                    }
                )
                if (!response.ok) {
                    const data = await response.json().catch(() => null)
                    if (!isStop && data?.detail) {
                        setControlError(String(data.detail))
                    }
                }
            } catch {
                // Aborted move requests or transient errors are safely covered
                // by immediate stop packets and short Pi dead-man timeout.
            } finally {
                if (controller && moveAbortRef.current === controller) {
                    moveAbortRef.current = null
                }
            }
        },
        [robotId, speedScale]
    )

    const scheduleKeepalive = useCallback(
        (delayMs = 110) => {
            clearKeepaliveTimer()
            if (activeKeysRef.current.size === 0) return
            keepaliveTimerRef.current = window.setTimeout(() => {
                keepaliveTimerRef.current = null
                const list = Array.from(activeKeysRef.current)
                if (list.length > 0) {
                    void sendTeleop(list, false, 320)
                    scheduleKeepalive(100)
                }
            }, delayMs)
        },
        [clearKeepaliveTimer, sendTeleop]
    )

    const dispatchImmediateStop = useCallback(() => {
        clearKeepaliveTimer()
        clearBackupStopTimer()
        void sendTeleop([], true)
        // Send one redundant stop pulse 40ms later if still idle, protecting
        // against a dropped Wi-Fi packet without interfering with rapid re-presses.
        backupStopTimerRef.current = window.setTimeout(() => {
            backupStopTimerRef.current = null
            if (activeKeysRef.current.size === 0) {
                void sendTeleop([], true)
            }
        }, 40)
    }, [clearKeepaliveTimer, clearBackupStopTimer, sendTeleop])

    const releaseAllWasd = useCallback(() => {
        activeKeysRef.current.clear()
        pointerKeysRef.current.clear()
        setActiveKeys([])
        dispatchImmediateStop()
    }, [dispatchImmediateStop])

    const pressWasdKey = useCallback(
        (key: string, fromPointer = false) => {
            if (!canDriveWasd) return
            const upper = key.toUpperCase()
            if (!['W', 'A', 'S', 'D'].includes(upper)) return
            if (fromPointer) {
                pointerKeysRef.current.add(upper)
            }
            if (!activeKeysRef.current.has(upper)) {
                clearBackupStopTimer()
                activeKeysRef.current.add(upper)
                const list = Array.from(activeKeysRef.current)
                setActiveKeys(list)
                // Short 220ms TTL on initial press so quick taps cannot coast,
                // followed by 100ms keepalive pulses (320ms TTL) only if still held.
                void sendTeleop(list, false, 220)
                scheduleKeepalive(110)
            }
        },
        [canDriveWasd, clearBackupStopTimer, sendTeleop, scheduleKeepalive]
    )

    const releaseWasdKey = useCallback(
        (key: string) => {
            const upper = key.toUpperCase()
            pointerKeysRef.current.delete(upper)
            if (activeKeysRef.current.delete(upper)) {
                const list = Array.from(activeKeysRef.current)
                setActiveKeys(list)
                if (list.length === 0) {
                    dispatchImmediateStop()
                } else {
                    void sendTeleop(list, false, 220)
                    scheduleKeepalive(100)
                }
            }
        },
        [dispatchImmediateStop, sendTeleop, scheduleKeepalive]
    )

    const releasePointerWasd = useCallback(() => {
        if (pointerKeysRef.current.size === 0) return
        let changed = false
        for (const k of pointerKeysRef.current) {
            if (activeKeysRef.current.delete(k)) {
                changed = true
            }
        }
        pointerKeysRef.current.clear()
        if (changed) {
            const list = Array.from(activeKeysRef.current)
            setActiveKeys(list)
            if (list.length === 0) {
                dispatchImmediateStop()
            } else {
                void sendTeleop(list, false, 220)
                scheduleKeepalive(100)
            }
        }
    }, [dispatchImmediateStop, sendTeleop, scheduleKeepalive])

    // Keyboard WASD listener + per-hold keepalive + instant release stop (<50ms)
    useEffect(() => {
        if (!canDriveWasd) {
            if (activeKeysRef.current.size > 0 || pointerKeysRef.current.size > 0) {
                activeKeysRef.current.clear()
                pointerKeysRef.current.clear()
                setActiveKeys([])
                dispatchImmediateStop()
            }
            return
        }

        function onKeyDown(e: KeyboardEvent) {
            const target = e.target as HTMLElement | null
            if (
                target &&
                (target.tagName === 'INPUT' ||
                    target.tagName === 'SELECT' ||
                    target.tagName === 'TEXTAREA')
            ) {
                return
            }

            if (e.code === 'Space') {
                e.preventDefault()
                releaseAllWasd()
                return
            }

            const key = extractWasdKey(e)
            if (key) {
                e.preventDefault()
                if (!e.repeat) {
                    pressWasdKey(key, false)
                }
            }
        }

        function onKeyUp(e: KeyboardEvent) {
            const key = extractWasdKey(e)
            if (key) {
                e.preventDefault()
                releaseWasdKey(key)
            }
        }

        function onWindowBlur() {
            releaseAllWasd()
        }

        function onVisibilityChange() {
            if (document.hidden) {
                releaseAllWasd()
            }
        }

        window.addEventListener('keydown', onKeyDown)
        window.addEventListener('keyup', onKeyUp)
        window.addEventListener('mouseup', releasePointerWasd)
        window.addEventListener('touchend', releasePointerWasd)
        window.addEventListener('touchcancel', releasePointerWasd)
        window.addEventListener('pointerup', releasePointerWasd)
        window.addEventListener('pointercancel', releasePointerWasd)
        window.addEventListener('blur', onWindowBlur)
        document.addEventListener('visibilitychange', onVisibilityChange)

        return () => {
            window.removeEventListener('keydown', onKeyDown)
            window.removeEventListener('keyup', onKeyUp)
            window.removeEventListener('mouseup', releasePointerWasd)
            window.removeEventListener('touchend', releasePointerWasd)
            window.removeEventListener('touchcancel', releasePointerWasd)
            window.removeEventListener('pointerup', releasePointerWasd)
            window.removeEventListener('pointercancel', releasePointerWasd)
            window.removeEventListener('blur', onWindowBlur)
            document.removeEventListener('visibilitychange', onVisibilityChange)
            clearKeepaliveTimer()
            clearBackupStopTimer()
        }
    }, [
        canDriveWasd,
        pressWasdKey,
        releaseWasdKey,
        releasePointerWasd,
        releaseAllWasd,
        dispatchImmediateStop,
        clearKeepaliveTimer,
        clearBackupStopTimer
    ])

    async function switchControlMode(nextMode: RobotControlMode) {
        if (controlBusy || nextMode === controlMode) return
        releaseAllWasd()
        setPickGoalMode(false)
        setPickInitialPoseMode(false)
        setPickWaypointMode(false)
        setPlaceNodeMode(false)
        await postRobotControl('mode', { mode: nextMode })
    }

    const goalPixel =
        map?.available && goalTarget
            ? worldToPixel(
                goalTarget.x,
                goalTarget.y,
                map.origin,
                map.resolution,
                map.height
            )
            : null

    const initialPosePixel =
        map?.available && initialPoseTarget
            ? worldToPixel(
                initialPoseTarget.x,
                initialPoseTarget.y,
                map.origin,
                map.resolution,
                map.height
            )
            : null

    const waypointPixels = map?.available
        ? waypoints.map((wp) => ({
            wp,
            ...worldToPixel(
                wp.x,
                wp.y,
                map.origin,
                map.resolution,
                map.height
            )
        }))
        : []

    async function postRobotControl(path: string, payload?: unknown) {
        if (controlBusy) return
        setControlBusy(true)
        setControlError('')
        setControlMessage('')

        try {
            const response = await fetch(
                `/api/robots/${encodeURIComponent(robotId)}/${path}`,
                {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify(payload ?? {}),
                    cache: 'no-store'
                }
            )
            const data = await response.json().catch(() => null)
            if (!response.ok) {
                const detail =
                    data && typeof data === 'object' && 'detail' in data
                        ? String(data.detail)
                        : `HTTP ${response.status}`
                throw new Error(detail)
            }
            setControlMessage(
                `${path.toUpperCase()} sent (${data?.status ?? data?.action ?? 'OK'})`
            )
        } catch (err) {
            setControlError(String(err))
        } finally {
            setControlBusy(false)
        }
    }

    async function handleMapClick(event: MouseEvent<SVGSVGElement>) {
        if (
            (!pickGoalMode &&
                !placeNodeMode &&
                !pickInitialPoseMode &&
                !pickWaypointMode) ||
            !map?.available
        ) {
            return
        }
        const rect = event.currentTarget.getBoundingClientRect()
        if (rect.width <= 0 || rect.height <= 0) return

        const px = ((event.clientX - rect.left) / rect.width) * map.width
        const py = ((event.clientY - rect.top) / rect.height) * map.height
        const world = pixelToWorld(
            px,
            py,
            map.origin,
            map.resolution,
            map.height
        )

        if (pickInitialPoseMode) {
            setInitialPoseTarget((prev) => ({
                x: Number(world.x.toFixed(3)),
                y: Number(world.y.toFixed(3)),
                yawDeg: prev?.yawDeg ?? 0
            }))
            setPickInitialPoseMode(false)
            return
        }

        if (pickWaypointMode) {
            setWaypoints((prev) => {
                if (prev.length >= 20) return prev
                const nextX = Number(world.x.toFixed(3))
                const nextY = Number(world.y.toFixed(3))
                let yawDeg = 0
                if (prev.length > 0) {
                    const last = prev[prev.length - 1]
                    yawDeg = Math.round(
                        (Math.atan2(nextY - last.y, nextX - last.x) * 180) /
                            Math.PI
                    )
                }
                return [...prev, { x: nextX, y: nextY, yawDeg }]
            })
            return
        }

        if (placeNodeMode) {
            const targetNodeId = placeNodeId || nodes[0]?.node_id || ''
            setPlaceNodeMode(false)
            if (!targetNodeId) return
            setControlBusy(true)
            setControlError('')
            setControlMessage('')
            try {
                const res = await fetch(
                    `/api/nodes/${encodeURIComponent(targetNodeId)}/placement`,
                    {
                        method: 'POST',
                        headers: { 'Content-Type': 'application/json' },
                        body: JSON.stringify({
                            map_id: map.map_id,
                            map_x: Number(world.x.toFixed(3)),
                            map_y: Number(world.y.toFixed(3)),
                            map_frame: map.frame_id
                        }),
                        cache: 'no-store'
                    }
                )
                const data = await res.json().catch(() => null)
                if (!res.ok) {
                    throw new Error(
                        data?.detail ? String(data.detail) : `HTTP ${res.status}`
                    )
                }
                setControlMessage(
                    `Placed ${targetNodeId} at (${world.x.toFixed(2)}m, ${world.y.toFixed(2)}m) on ${map.map_id}`
                )
            } catch (err) {
                setControlError(String(err))
            } finally {
                setControlBusy(false)
            }
            return
        }

        setGoalTarget((prev) => ({
            x: Number(world.x.toFixed(3)),
            y: Number(world.y.toFixed(3)),
            yawDeg: prev?.yawDeg ?? 0
        }))
        setPickGoalMode(false)
    }

    return (
        <section className="card fs-map-panel">
            <div className="fs-map-header">
                <div>
                    <h2>LiDAR / SLAM Map</h2>
                    <p className="muted">
                        FIRE SCOUT — Robot Mapping &amp; Live Pose Alignment
                    </p>
                </div>

                <span className="fs-map-status">
                    {map?.available
                        ? map.source === 'demo'
                            ? 'DEMO MAP'
                            : map.source === 'ros2_live_slam'
                                ? 'LIVE SLAM MAP'
                                : 'ROS MAP LOADED'
                        : 'WAITING FOR MAP'}
                </span>
            </div>

            {/* CP8-B4: ROBOT LIVE STATUS BAR */}
            <div className="fs-robot-live">
                <div className="fs-robot-live-head">
                    <div className="fs-robot-live-title">
                        <strong>Robot Live ({robotId})</strong>
                        <span className={`fs-robot-badge ${connectionBadgeClass}`}>
                            {robotLoading && !robot
                                ? 'LOADING'
                                : robot
                                    ? robot.connection_status
                                    : 'NO DATA'}
                        </span>
                        <span className={`fs-robot-badge pose-${poseBadgeClass}`}>
                            POSE: {robot ? robot.pose_status.toUpperCase() : 'UNAVAILABLE'}
                        </span>
                        {robot?.collision?.monitor_active && (
                            <span
                                className={`fs-robot-badge ${
                                    robot.collision.blocked
                                        ? 'offline'
                                        : robot.collision.active
                                            ? 'pose-stale'
                                            : 'online'
                                }`}
                            >
                                {robot.collision.blocked
                                    ? 'COLLISION STOP'
                                    : robot.collision.active
                                        ? `COLLISION: ${robot.collision.action}`
                                        : 'SHIELD: CLEAR'}
                            </span>
                        )}
                    </div>

                    {robot && (
                        <span className="fs-robot-live-reason">
                            {formatPoseReason(robot.pose_reason)}
                        </span>
                    )}
                </div>

                {robotError && (
                    <div className="error">
                        Cannot load robot status: {robotError}
                    </div>
                )}

                {!robotLoading && !robot && !robotError && (
                    <p className="muted fs-robot-live-empty">
                        No live MQTT telemetry recorded for {robotId} yet.
                    </p>
                )}

                {robot && (
                    <div className="fs-robot-live-grid">
                        <div>
                            <span>Heartbeat</span>
                            <strong>{formatAge(robot.heartbeat_age_seconds)}</strong>
                        </div>

                        <div>
                            <span>TF Status</span>
                            <strong>
                                {robot.tf_status ?? 'unknown'}
                                {robot.tf_age_seconds != null
                                    ? ` (${robot.tf_age_seconds.toFixed(2)}s)`
                                    : ''}
                            </strong>
                        </div>

                        <div>
                            <span>Pose Age</span>
                            <strong>{formatAge(robot.pose_age_seconds)}</strong>
                        </div>

                        <div>
                            <span>World Pose (map)</span>
                            <strong>
                                {robot.pose
                                    ? `x=${robot.pose.x.toFixed(2)}m, y=${robot.pose.y.toFixed(2)}m`
                                    : 'Unavailable'}
                            </strong>
                        </div>

                        <div>
                            <span>Heading (yaw)</span>
                            <strong>
                                {robot.pose && yawDeg != null
                                    ? `${robot.pose.yaw.toFixed(2)} rad (${yawDeg.toFixed(1)}°)`
                                    : '--'}
                            </strong>
                        </div>

                        <div>
                            <span>Map Alignment</span>
                            <strong>
                                {!map?.available
                                    ? 'Waiting for map'
                                    : !robotAlignment
                                        ? 'No pose'
                                        : !robotAlignment.frameMatch
                                            ? `Frame mismatch (${robot.pose?.frame_id} ≠ ${map.frame_id})`
                                            : !robotAlignment.inBounds
                                                ? `Out of bounds (${robotAlignment.pixel.x.toFixed(0)}, ${robotAlignment.pixel.y.toFixed(0)} px)`
                                                : isDemoMap && robot.pose_status !== 'fresh'
                                                    ? 'Demo map active (stale real pose hidden)'
                                                    : `(${robotAlignment.pixel.x.toFixed(1)}, ${robotAlignment.pixel.y.toFixed(1)}) px`}
                            </strong>
                        </div>
                        <div>
                            <span>LiDAR Obstacles</span>
                            <strong>
                                {!robot.obstacles || robot.obstacles.status === 'unavailable'
                                    ? 'No scan'
                                    : robot.obstacles.status === 'fresh'
                                        ? `${robot.obstacles.point_count} pts (LIVE)`
                                        : 'Stale'}
                            </strong>
                        </div>

                        <div>
                            <span>Robot Size</span>
                            <strong>
                                {Math.round(ROBOT_WIDTH_M * 100)}×
                                {Math.round(ROBOT_LENGTH_M * 100)}×
                                {Math.round(ROBOT_HEIGHT_M * 100)} cm
                            </strong>
                        </div>
                    </div>
                )}

                {surrounding && (
                    <div className="fs-surround-bar">
                        <span className="fs-surround-title">360° LiDAR Distance:</span>
                        <span
                            className={
                                surrounding.front != null && surrounding.front < 0.4
                                    ? 'fs-dist-warn'
                                    : ''
                            }
                        >
                            Front:{' '}
                            <strong>
                                {surrounding.front != null
                                    ? `${surrounding.front.toFixed(2)}m`
                                    : '--'}
                            </strong>
                        </span>
                        <span
                            className={
                                surrounding.left != null && surrounding.left < 0.4
                                    ? 'fs-dist-warn'
                                    : ''
                            }
                        >
                            Left:{' '}
                            <strong>
                                {surrounding.left != null
                                    ? `${surrounding.left.toFixed(2)}m`
                                    : '--'}
                            </strong>
                        </span>
                        <span
                            className={
                                surrounding.right != null && surrounding.right < 0.4
                                    ? 'fs-dist-warn'
                                    : ''
                            }
                        >
                            Right:{' '}
                            <strong>
                                {surrounding.right != null
                                    ? `${surrounding.right.toFixed(2)}m`
                                    : '--'}
                            </strong>
                        </span>
                        <span
                            className={
                                surrounding.back != null && surrounding.back < 0.4
                                    ? 'fs-dist-warn'
                                    : ''
                            }
                        >
                            Back:{' '}
                            <strong>
                                {surrounding.back != null
                                    ? `${surrounding.back.toFixed(2)}m`
                                    : '--'}
                            </strong>
                        </span>
                        <span
                            className={
                                surrounding.nearest != null && surrounding.nearest < 0.4
                                    ? 'fs-dist-warn'
                                    : ''
                            }
                        >
                            Nearest:{' '}
                            <strong>
                                {surrounding.nearest != null
                                    ? `${surrounding.nearest.toFixed(2)}m`
                                    : '--'}
                            </strong>
                        </span>
                    </div>
                )}

                {/* CP10: 2-MODE OPERATOR SAFETY & CONTROL BAR */}
                <div className="fs-robot-controls">
                    {!canControl ? (
                        <>
                            <div className="fs-readonly-notice">
                                Chế độ chỉ xem (<strong>Viewer</strong>) — chỉ tài khoản{' '}
                                <strong>Operator</strong> mới có quyền điều khiển robot, gửi
                                Waypoints hoặc bấm E-STOP.
                            </div>
                            {estopActive && (
                                <div className="fs-estop-banner">
                                    E-STOP ACTIVE — Both Auto Nav &amp; Manual WASD are locked (
                                    {robot?.control?.estop_reason ?? 'Operator E-STOP'})
                                </div>
                            )}
                            {robot?.collision?.active && (
                                <div
                                    className={
                                        robot.collision.blocked
                                            ? 'fs-estop-banner'
                                            : 'fs-collision-warn-banner'
                                    }
                                >
                                    {robot.collision.blocked
                                        ? 'COLLISION MONITOR STOP'
                                        : `COLLISION MONITOR ${robot.collision.action}`}
                                    {robot.collision.polygon_name
                                        ? ` (${robot.collision.polygon_name})`
                                        : ''}
                                </div>
                            )}
                        </>
                    ) : (
                    <>
                    <div className="fs-mode-bar">
                        <div className="fs-mode-switch" role="group" aria-label="Robot control mode">
                            <button
                                type="button"
                                className={`fs-mode-btn ${isAutoMode ? 'active-auto' : ''}`}
                                disabled={controlBusy}
                                onClick={() => void switchControlMode('AUTO_NODE_NAV')}
                            >
                                Mode 1: Auto Nav to Node
                            </button>

                            <button
                                type="button"
                                className={`fs-mode-btn ${isManualMode ? 'active-manual' : ''}`}
                                disabled={controlBusy}
                                onClick={() => void switchControlMode('MANUAL_WASD')}
                            >
                                Mode 2: Manual WASD Teleop
                            </button>
                        </div>

                        <div className="fs-estop-group">
                            <button
                                type="button"
                                className="fs-btn-estop"
                                disabled={controlBusy}
                                onClick={() => {
                                    releaseAllWasd()
                                    void postRobotControl('estop', {
                                        action: 'STOP',
                                        reason: 'Operator dashboard E-STOP'
                                    })
                                }}
                            >
                                E-STOP
                            </button>

                            {estopActive && (
                                <button
                                    type="button"
                                    className="fs-btn-clear-estop"
                                    disabled={controlBusy}
                                    onClick={() =>
                                        void postRobotControl('estop', {
                                            action: 'CLEAR',
                                            reason: 'Cleared by operator'
                                        })
                                    }
                                >
                                    Clear E-STOP
                                </button>
                            )}
                        </div>
                    </div>

                    {estopActive && (
                        <div className="fs-estop-banner">
                            E-STOP ACTIVE — Both Auto Nav &amp; Manual WASD are locked (
                            {robot?.control?.estop_reason ?? 'Operator E-STOP'})
                        </div>
                    )}

                    {robot?.collision?.active && (
                        <div
                            className={
                                robot.collision.blocked
                                    ? 'fs-estop-banner'
                                    : 'fs-collision-warn-banner'
                            }
                        >
                            COLLISION MONITOR {robot.collision.action}
                            {robot.collision.polygon_name
                                ? ` — Polygon: ${robot.collision.polygon_name}`
                                : ''}
                            {robot.collision.mode
                                ? ` (mode: ${robot.collision.mode})`
                                : ''}
                        </div>
                    )}

                    {/* MODE 1: AUTO NAVIGATION TO SENSOR NODE & MAP GOAL */}
                    {isAutoMode && (
                        <>
                            {nodes.length > 0 && (
                                <div className="fs-robot-controls-row fs-node-nav-row">
                                    <label className="fs-inline-field">
                                        Target ESP32 Node
                                        <select
                                            className="fs-btn-ctrl"
                                            value={navNodeId || nodes[0]?.node_id || ''}
                                            onChange={(e) => setNavNodeId(e.target.value)}
                                        >
                                            {nodes.map((n) => {
                                                const placed =
                                                    n.map_x != null && n.map_y != null
                                                return (
                                                    <option key={n.node_id} value={n.node_id}>
                                                        {n.node_id}{' '}
                                                        {placed
                                                            ? `(${n.map_x?.toFixed(1)}, ${n.map_y?.toFixed(1)})`
                                                            : '(not on map)'}
                                                    </option>
                                                )
                                            })}
                                        </select>
                                    </label>

                                    <label className="fs-inline-field">
                                        Standoff
                                        <select
                                            className="fs-btn-ctrl"
                                            value={standoffM}
                                            onChange={(e) =>
                                                setStandoffM(Number(e.target.value))
                                            }
                                        >
                                            <option value={0.6}>0.6 m</option>
                                            <option value={0.8}>0.8 m</option>
                                            <option value={1.0}>1.0 m</option>
                                            <option value={1.2}>1.2 m</option>
                                        </select>
                                    </label>

                                    <button
                                        type="button"
                                        className="fs-btn-ctrl primary"
                                        disabled={!canNavigateToNode}
                                        onClick={() => {
                                            if (!selectedNavNode) return
                                            void postRobotControl('navigate-to-node', {
                                                node_id: selectedNavNode.node_id,
                                                standoff_m: standoffM,
                                                command_type: 'NAVIGATE_AND_INSPECT'
                                            })
                                        }}
                                    >
                                        Auto Navigate to Node
                                    </button>
                                </div>
                            )}

                            <div className="fs-robot-controls-row">
                                <button
                                    type="button"
                                    className="fs-btn-ctrl"
                                    disabled={controlBusy || !robot?.is_online}
                                    onClick={() => void postRobotControl('inspect', {})}
                                >
                                    Inspect Here (LiDAR)
                                </button>

                                <button
                                    type="button"
                                    className={`fs-btn-ctrl ${pickGoalMode ? 'active' : ''}`}
                                    disabled={!map?.available}
                                    onClick={() => {
                                        setPlaceNodeMode(false)
                                        setPickInitialPoseMode(false)
                                        setPickWaypointMode(false)
                                        setPickGoalMode((v) => !v)
                                    }}
                                >
                                    {pickGoalMode
                                        ? 'Click on Map...'
                                        : 'Pick Custom Goal'}
                                </button>

                                <button
                                    type="button"
                                    className="fs-btn-ctrl primary"
                                    disabled={!canDispatchGoal}
                                    onClick={() => {
                                        if (!goalTarget) return
                                        void postRobotControl('goal', {
                                            x: goalTarget.x,
                                            y: goalTarget.y,
                                            yaw: (goalTarget.yawDeg * Math.PI) / 180,
                                            command_type: 'NAVIGATE_AND_INSPECT'
                                        })
                                    }}
                                >
                                    Send Custom Goal
                                </button>

                                <button
                                    type="button"
                                    className={`fs-btn-ctrl ${pickWaypointMode ? 'active' : ''}`}
                                    disabled={!map?.available}
                                    onClick={() => {
                                        setPickGoalMode(false)
                                        setPlaceNodeMode(false)
                                        setPickInitialPoseMode(false)
                                        setPickWaypointMode((v) => !v)
                                    }}
                                >
                                    {pickWaypointMode
                                        ? `Adding Waypoints (${waypoints.length})...`
                                        : `Add Waypoints (${waypoints.length})`}
                                </button>

                                <button
                                    type="button"
                                    className="fs-btn-ctrl"
                                    disabled={controlBusy || !robot?.is_online}
                                    onClick={() => void postRobotControl('cancel')}
                                >
                                    Cancel Goal
                                </button>

                                <button
                                    type="button"
                                    className={`fs-btn-ctrl ${pickInitialPoseMode ? 'active' : ''}`}
                                    disabled={!map?.available}
                                    onClick={() => {
                                        setPickGoalMode(false)
                                        setPlaceNodeMode(false)
                                        setPickWaypointMode(false)
                                        setPickInitialPoseMode((v) => !v)
                                    }}
                                >
                                    {pickInitialPoseMode
                                        ? 'Click Map for AMCL Init...'
                                        : 'Set Initial Pose'}
                                </button>

                                <button
                                    type="button"
                                    className="fs-btn-ctrl"
                                    disabled={controlBusy || !robot?.is_online}
                                    onClick={() =>
                                        void postRobotControl('global-localization')
                                    }
                                >
                                    Global Localization
                                </button>

                                {nodes.length > 0 && map?.available && (
                                    <>
                                        <select
                                            className="fs-btn-ctrl"
                                            value={placeNodeId || nodes[0]?.node_id || ''}
                                            onChange={(e) => setPlaceNodeId(e.target.value)}
                                        >
                                            {nodes.map((n) => (
                                                <option key={n.node_id} value={n.node_id}>
                                                    {n.node_id}
                                                </option>
                                            ))}
                                        </select>

                                        <button
                                            type="button"
                                            className={`fs-btn-ctrl ${placeNodeMode ? 'active' : ''}`}
                                            disabled={controlBusy}
                                            onClick={() => {
                                                setPickGoalMode(false)
                                                setPickInitialPoseMode(false)
                                                setPickWaypointMode(false)
                                                setPlaceNodeMode((v) => !v)
                                            }}
                                        >
                                            {placeNodeMode
                                                ? 'Click Map to Place ESP32...'
                                                : 'Place ESP32 on Map'}
                                        </button>
                                    </>
                                )}
                            </div>

                            {initialPoseTarget && (
                                <div className="fs-goal-preview">
                                    <span>
                                        AMCL Initial Pose:{' '}
                                        <strong>
                                            x={initialPoseTarget.x.toFixed(2)}m, y=
                                            {initialPoseTarget.y.toFixed(2)}m
                                        </strong>
                                    </span>
                                    <label>
                                        Yaw (°):
                                        <input
                                            type="number"
                                            min={-180}
                                            max={180}
                                            step={15}
                                            value={initialPoseTarget.yawDeg}
                                            onChange={(e) =>
                                                setInitialPoseTarget((prev) =>
                                                    prev
                                                        ? {
                                                            ...prev,
                                                            yawDeg: Number(e.target.value) || 0
                                                        }
                                                        : null
                                                )
                                            }
                                        />
                                    </label>
                                    <button
                                        type="button"
                                        className="fs-btn-ctrl primary"
                                        disabled={!canApplyInitialPose}
                                        onClick={() => {
                                            void postRobotControl('initial-pose', {
                                                x: initialPoseTarget.x,
                                                y: initialPoseTarget.y,
                                                yaw:
                                                    (initialPoseTarget.yawDeg * Math.PI) /
                                                    180
                                            })
                                        }}
                                    >
                                        Apply Initial Pose
                                    </button>
                                    <button
                                        type="button"
                                        className="fs-btn-ctrl"
                                        onClick={() => setInitialPoseTarget(null)}
                                    >
                                        Clear
                                    </button>
                                </div>
                            )}

                            {waypoints.length > 0 && (
                                <div className="fs-goal-preview">
                                    <span>
                                        Waypoints Patrol:{' '}
                                        <strong>{waypoints.length} points</strong>
                                    </span>
                                    <label>
                                        Loops:
                                        <input
                                            type="number"
                                            min={0}
                                            max={10}
                                            step={1}
                                            value={waypointLoops}
                                            onChange={(e) =>
                                                setWaypointLoops(
                                                    Math.max(
                                                        0,
                                                        Math.min(10, Number(e.target.value) || 0)
                                                    )
                                                )
                                            }
                                        />
                                    </label>
                                    <button
                                        type="button"
                                        className="fs-btn-ctrl primary"
                                        disabled={!canSendWaypoints}
                                        onClick={() => {
                                            setPickWaypointMode(false)
                                            void postRobotControl('waypoints', {
                                                waypoints: waypoints.map((wp) => ({
                                                    x: wp.x,
                                                    y: wp.y,
                                                    yaw: (wp.yawDeg * Math.PI) / 180
                                                })),
                                                loops: waypointLoops
                                            })
                                        }}
                                    >
                                        Start Waypoints
                                    </button>
                                    <button
                                        type="button"
                                        className="fs-btn-ctrl"
                                        onClick={() =>
                                            setWaypoints((prev) => prev.slice(0, -1))
                                        }
                                    >
                                        Undo
                                    </button>
                                    <button
                                        type="button"
                                        className="fs-btn-ctrl"
                                        onClick={() => {
                                            setPickWaypointMode(false)
                                            setWaypoints([])
                                        }}
                                    >
                                        Clear Waypoints
                                    </button>
                                </div>
                            )}
                        </>
                    )}

                    {/* MODE 2: SPECIAL MANUAL WASD TELEOP */}
                    {isManualMode && (
                        <div className="fs-wasd-panel">
                            <div className="fs-wasd-pad" aria-label="WASD manual teleop controls">
                                <div className="fs-wasd-row">
                                    <button
                                        type="button"
                                        className={`fs-wasd-key ${activeKeys.includes('W') ? 'pressed' : ''}`}
                                        disabled={!canDriveWasd}
                                        onPointerDown={(e) => {
                                            e.preventDefault()
                                            pressWasdKey('W', true)
                                        }}
                                        onPointerUp={() => releaseWasdKey('W')}
                                        onPointerLeave={() => releaseWasdKey('W')}
                                        onPointerCancel={() => releaseWasdKey('W')}
                                        onMouseUp={() => releaseWasdKey('W')}
                                        onTouchEnd={(e) => {
                                            e.preventDefault()
                                            releaseWasdKey('W')
                                        }}
                                        onTouchCancel={() => releaseWasdKey('W')}
                                        onContextMenu={(e) => e.preventDefault()}
                                    >
                                        W
                                    </button>
                                </div>
                                <div className="fs-wasd-row">
                                    <button
                                        type="button"
                                        className={`fs-wasd-key ${activeKeys.includes('A') ? 'pressed' : ''}`}
                                        disabled={!canDriveWasd}
                                        onPointerDown={(e) => {
                                            e.preventDefault()
                                            pressWasdKey('A', true)
                                        }}
                                        onPointerUp={() => releaseWasdKey('A')}
                                        onPointerLeave={() => releaseWasdKey('A')}
                                        onPointerCancel={() => releaseWasdKey('A')}
                                        onMouseUp={() => releaseWasdKey('A')}
                                        onTouchEnd={(e) => {
                                            e.preventDefault()
                                            releaseWasdKey('A')
                                        }}
                                        onTouchCancel={() => releaseWasdKey('A')}
                                        onContextMenu={(e) => e.preventDefault()}
                                    >
                                        A
                                    </button>
                                    <button
                                        type="button"
                                        className={`fs-wasd-key ${activeKeys.includes('S') ? 'pressed' : ''}`}
                                        disabled={!canDriveWasd}
                                        onPointerDown={(e) => {
                                            e.preventDefault()
                                            pressWasdKey('S', true)
                                        }}
                                        onPointerUp={() => releaseWasdKey('S')}
                                        onPointerLeave={() => releaseWasdKey('S')}
                                        onPointerCancel={() => releaseWasdKey('S')}
                                        onMouseUp={() => releaseWasdKey('S')}
                                        onTouchEnd={(e) => {
                                            e.preventDefault()
                                            releaseWasdKey('S')
                                        }}
                                        onTouchCancel={() => releaseWasdKey('S')}
                                        onContextMenu={(e) => e.preventDefault()}
                                    >
                                        S
                                    </button>
                                    <button
                                        type="button"
                                        className={`fs-wasd-key ${activeKeys.includes('D') ? 'pressed' : ''}`}
                                        disabled={!canDriveWasd}
                                        onPointerDown={(e) => {
                                            e.preventDefault()
                                            pressWasdKey('D', true)
                                        }}
                                        onPointerUp={() => releaseWasdKey('D')}
                                        onPointerLeave={() => releaseWasdKey('D')}
                                        onPointerCancel={() => releaseWasdKey('D')}
                                        onMouseUp={() => releaseWasdKey('D')}
                                        onTouchEnd={(e) => {
                                            e.preventDefault()
                                            releaseWasdKey('D')
                                        }}
                                        onTouchCancel={() => releaseWasdKey('D')}
                                        onContextMenu={(e) => e.preventDefault()}
                                    >
                                        D
                                    </button>
                                </div>
                            </div>

                            <div className="fs-wasd-info">
                                <div className="fs-robot-controls-row">
                                    <label className="fs-inline-field">
                                        Speed
                                        <select
                                            className="fs-btn-ctrl"
                                            value={speedScale}
                                            onChange={(e) =>
                                                setSpeedScale(Number(e.target.value))
                                            }
                                        >
                                            <option value={0.5}>Slow (50% · 0.10 m/s · 0.63 rad/s)</option>
                                            <option value={0.75}>Normal (75% · 0.15 m/s · 0.94 rad/s)</option>
                                            <option value={1.0}>Max (100% · 0.20 m/s · 1.25 rad/s)</option>
                                        </select>
                                    </label>

                                    <button
                                        type="button"
                                        className="fs-btn-ctrl"
                                        onClick={releaseAllWasd}
                                    >
                                        STOP (Space)
                                    </button>

                                    <button
                                        type="button"
                                        className="fs-btn-ctrl"
                                        disabled={controlBusy || !robot?.is_online}
                                        onClick={() => void postRobotControl('inspect', {})}
                                    >
                                        Inspect Here (LiDAR)
                                    </button>
                                </div>

                                <p className="muted fs-ctrl-msg">
                                    Hold keyboard <strong>W / A / S / D</strong> (or buttons) to drive ·
                                    Release or press <strong>Space</strong> to stop immediately
                                    (direct /cmd_vel · 220–320 ms TTL · Active keys:{' '}
                                    <strong>
                                        {activeKeys.length ? activeKeys.join('+') : 'IDLE'}
                                    </strong>
                                    ).
                                </p>
                            </div>
                        </div>
                    )}

                    {goalTarget && (
                        <div className="fs-goal-preview">
                            <span>
                                Selected Goal:{' '}
                                <strong>
                                    x={goalTarget.x.toFixed(2)}m, y=
                                    {goalTarget.y.toFixed(2)}m
                                </strong>
                            </span>
                            <label>
                                Yaw (°):
                                <input
                                    type="number"
                                    min={-180}
                                    max={180}
                                    step={15}
                                    value={goalTarget.yawDeg}
                                    onChange={(e) =>
                                        setGoalTarget((prev) =>
                                            prev
                                                ? {
                                                    ...prev,
                                                    yawDeg: Number(e.target.value) || 0
                                                }
                                                : null
                                        )
                                    }
                                />
                            </label>
                            <button
                                type="button"
                                className="fs-btn-ctrl"
                                onClick={() => setGoalTarget(null)}
                            >
                                Clear Pin
                            </button>
                        </div>
                    )}

                    {robot?.control?.last_command && (
                        <div className="fs-last-cmd">
                            <span>
                                Last Command:{' '}
                                <strong>
                                    {robot.control.last_command.status}
                                </strong>
                            </span>
                            <span>
                                {robot.control.last_command.detail}
                            </span>
                            {robot.control.last_command.clearance_m != null && (
                                <span className="fs-robot-badge pose-fresh">
                                    Clearance:{' '}
                                    {robot.control.last_command.clearance_m.toFixed(2)}m (
                                    {robot.control.last_command.edge_state ?? 'UNKNOWN'})
                                </span>
                            )}
                            {robot.control.last_command.waypoint_total != null && (
                                <span className="fs-robot-badge online">
                                    Waypoints:{' '}
                                    {robot.control.last_command.waypoint_index != null
                                        ? `${robot.control.last_command.waypoint_index + 1}/${robot.control.last_command.waypoint_total}`
                                        : `${robot.control.last_command.waypoint_total} total`}
                                </span>
                            )}
                            {robot.control.last_command.missed_waypoints &&
                                robot.control.last_command.missed_waypoints.length > 0 && (
                                    <span className="fs-robot-badge pose-stale">
                                        Missed: #
                                        {robot.control.last_command.missed_waypoints
                                            .map((i) => i + 1)
                                            .join(', #')}
                                    </span>
                                )}
                        </div>
                    )}

                    {controlMessage && (
                        <p className="muted fs-ctrl-msg">{controlMessage}</p>
                    )}

                    {controlError && (
                        <div className="error">{controlError}</div>
                    )}
                    </>
                    )}
                </div>
            </div>

            {error && (
                <div className="error">
                    Cannot load map: {error}
                </div>
            )}

            {loading && !map && (
                <p className="muted">Loading map status...</p>
            )}

            {!map?.available && !loading && (
                <div className="fs-map-empty">
                    <div className="fs-map-empty-icon">⌖</div>
                    <h3>No SLAM map available</h3>

                    <p>
                        Raspberry Pi 5 chưa cung cấp bản đồ.
                    </p>

                    <p className="muted">
                        Dashboard đã sẵn sàng hiển thị bản đồ
                        sau khi được lưu vào FIRE SCOUT Server.
                    </p>
                </div>
            )}

            {map?.available && (
                <>
                    <div className="fs-map-toolbar">
                        <span>
                            Frame: <strong>{map.frame_id}</strong>
                        </span>

                        <span>
                            Resolution:{' '}
                            <strong>{map.resolution} m/px</strong>
                        </span>

                        <span>
                            Origin:{' '}
                            <strong>
                                ({map.origin[0].toFixed(2)}, {map.origin[1].toFixed(2)}, {map.origin[2].toFixed(2)})
                            </strong>
                        </span>

                        <div className="fs-map-zoom">
                            <button
                                type="button"
                                onClick={() =>
                                    setZoom((v) => Math.max(25, v - 25))
                                }
                            >
                                −
                            </button>

                            <span>{zoom}%</span>

                            <button
                                type="button"
                                onClick={() =>
                                    setZoom((v) => Math.min(400, v + 25))
                                }
                            >
                                +
                            </button>

                            <button
                                type="button"
                                onClick={() => setZoom(100)}
                            >
                                Fit
                            </button>

                            <button
                                type="button"
                                onClick={() => setShowObstacles((v) => !v)}
                            >
                                {showObstacles ? 'LiDAR: ON' : 'LiDAR: OFF'}
                            </button>
                        </div>
                    </div>

                    <div className="fs-map-viewport">
                        <div
                            className="fs-map-canvas"
                            style={{ width: canvasWidthStyle }}
                        >
                            <svg
                                viewBox={`0 0 ${map.width} ${map.height}`}
                                role="img"
                                aria-label="FIRE SCOUT occupancy map"
                                className={
                                    pickGoalMode ||
                                    placeNodeMode ||
                                    pickInitialPoseMode ||
                                    pickWaypointMode
                                        ? 'fs-map-picking'
                                        : undefined
                                }
                                onClick={(e) => void handleMapClick(e)}
                            >
                                <image
                                    href={`${map.image_url}?v=${encodeURIComponent(map.updated_at)}`}
                                    x="0"
                                    y="0"
                                    width={map.width}
                                    height={map.height}
                                />

                                {/* LIVE LIDAR OBSTACLE OVERLAY (NEW OBSTACLES ON STATIC MAP) */}
                                {obstaclePixels.length > 0 && (
                                    <g aria-label="Live LiDAR obstacle hits">
                                        {obstaclePixels.map((pt, idx) => (
                                            <circle
                                                key={idx}
                                                cx={pt.x}
                                                cy={pt.y}
                                                r={obstacleDotRadius}
                                                fill="#ef4444"
                                                fillOpacity={0.9}
                                            />
                                        ))}
                                    </g>
                                )}

                                {markers.map(({ node, x, y }) => (
                                    <g key={node.node_id}>
                                        <circle
                                            cx={x}
                                            cy={y}
                                            r={markerRadius}
                                            fill={
                                                node.current_status === 'online'
                                                    ? '#22c55e'
                                                    : '#f97316'
                                            }
                                            stroke="#ffffff"
                                            strokeWidth={Math.max(0.25, markerRadius * 0.25)}
                                        />

                                        <text
                                            x={x + markerRadius * 1.4}
                                            y={y - markerRadius * 0.5}
                                            fill="#38bdf8"
                                            fontSize={labelFontSize}
                                            stroke="#0b1220"
                                            strokeWidth={labelStrokeWidth}
                                            paintOrder="stroke"
                                        >
                                            {node.node_id}
                                        </text>
                                    </g>
                                ))}

                                {/* AMCL INITIAL POSE PIN */}
                                {initialPosePixel && initialPoseTarget && (
                                    <g
                                        transform={`translate(${initialPosePixel.x}, ${initialPosePixel.y})`}
                                    >
                                        <circle
                                            cx={0}
                                            cy={0}
                                            r={Math.max(1.2, robotWidPx * 0.45)}
                                            fill="rgba(250, 204, 21, 0.25)"
                                            stroke="#facc15"
                                            strokeWidth={Math.max(0.25, robotWidPx * 0.08)}
                                        />
                                        <g
                                            transform={`rotate(${worldYawToSvgDeg(
                                                (initialPoseTarget.yawDeg * Math.PI) / 180,
                                                map.origin[2]
                                            )})`}
                                        >
                                            <line
                                                x1={0}
                                                y1={0}
                                                x2={Math.max(2.0, robotLenPx * 0.65)}
                                                y2={0}
                                                stroke="#facc15"
                                                strokeWidth={Math.max(0.25, robotWidPx * 0.09)}
                                                strokeLinecap="round"
                                            />
                                        </g>
                                        <text
                                            x={Math.max(1.8, robotLenPx * 0.6)}
                                            y={labelFontSize * 0.35}
                                            fill="#facc15"
                                            fontSize={labelFontSize}
                                            stroke="#0b1220"
                                            strokeWidth={labelStrokeWidth}
                                            paintOrder="stroke"
                                        >
                                            INIT
                                        </text>
                                    </g>
                                )}

                                {/* MULTI-WAYPOINT PATROL PATH */}
                                {waypointPixels.length > 0 && (
                                    <g aria-label="Waypoints patrol path">
                                        {waypointPixels.length > 1 && (
                                            <polyline
                                                fill="none"
                                                stroke="#a855f7"
                                                strokeWidth={Math.max(0.3, robotWidPx * 0.09)}
                                                strokeDasharray={`${Math.max(0.8, robotWidPx * 0.22)} ${Math.max(0.5, robotWidPx * 0.14)}`}
                                                points={waypointPixels
                                                    .map((p) => `${p.x},${p.y}`)
                                                    .join(' ')}
                                            />
                                        )}
                                        {waypointPixels.map((p, idx) => (
                                            <g
                                                key={`${p.x}-${p.y}-${idx}`}
                                                transform={`translate(${p.x}, ${p.y})`}
                                            >
                                                <circle
                                                    cx={0}
                                                    cy={0}
                                                    r={Math.max(1.0, markerRadius * 0.85)}
                                                    fill="#9333ea"
                                                    stroke="#ffffff"
                                                    strokeWidth={Math.max(0.2, markerRadius * 0.2)}
                                                />
                                                <text
                                                    x={Math.max(1.2, markerRadius * 1.1)}
                                                    y={labelFontSize * 0.35}
                                                    fill="#d8b4fe"
                                                    fontSize={labelFontSize}
                                                    stroke="#0b1220"
                                                    strokeWidth={labelStrokeWidth}
                                                    paintOrder="stroke"
                                                >
                                                    W{idx + 1}
                                                </text>
                                            </g>
                                        ))}
                                    </g>
                                )}

                                {/* SELECTED NAV2 GOAL PIN */}
                                {goalPixel && goalTarget && (
                                    <g
                                        transform={`translate(${goalPixel.x}, ${goalPixel.y})`}
                                    >
                                        <circle
                                            cx={0}
                                            cy={0}
                                            r={Math.max(1.2, robotWidPx * 0.45)}
                                            fill="rgba(56, 189, 248, 0.25)"
                                            stroke="#38bdf8"
                                            strokeWidth={Math.max(0.25, robotWidPx * 0.08)}
                                        />
                                        <g
                                            transform={`rotate(${worldYawToSvgDeg(
                                                (goalTarget.yawDeg * Math.PI) / 180,
                                                map.origin[2]
                                            )})`}
                                        >
                                            <line
                                                x1={0}
                                                y1={0}
                                                x2={Math.max(2.0, robotLenPx * 0.65)}
                                                y2={0}
                                                stroke="#38bdf8"
                                                strokeWidth={Math.max(0.25, robotWidPx * 0.09)}
                                                strokeLinecap="round"
                                            />
                                        </g>
                                        <text
                                            x={Math.max(1.8, robotLenPx * 0.6)}
                                            y={labelFontSize * 0.35}
                                            fill="#38bdf8"
                                            fontSize={labelFontSize}
                                            stroke="#0b1220"
                                            strokeWidth={labelStrokeWidth}
                                            paintOrder="stroke"
                                        >
                                            GOAL
                                        </text>
                                    </g>
                                )}

                                {/* CP8-C: REAL ROBOT TRUE-SCALE FOOTPRINT (30 cm x 26 cm) */}
                                {showRealRobotMarker && robot && robotAlignment && (
                                    <g
                                        transform={`translate(${robotAlignment.pixel.x}, ${robotAlignment.pixel.y})`}
                                    >
                                        {robot.pose_status === 'stale' && (
                                            <circle
                                                cx={0}
                                                cy={0}
                                                r={Math.max(robotLenPx, robotWidPx) * 0.72}
                                                fill="none"
                                                stroke="#f59e0b"
                                                strokeWidth={Math.max(0.25, robotWidPx * 0.08)}
                                                strokeDasharray={`${robotWidPx * 0.25} ${robotWidPx * 0.18}`}
                                            />
                                        )}

                                        <g transform={`rotate(${robotAlignment.svgAngleDeg})`}>
                                            {/* Forward heading indicator ray (+15 cm ahead of front bumper) */}
                                            <line
                                                x1={robotLenPx * 0.5}
                                                y1={0}
                                                x2={robotLenPx * 0.5 + 0.15 / resolution}
                                                y2={0}
                                                stroke={
                                                    robot.pose_status === 'fresh'
                                                        ? '#34d399'
                                                        : '#fbbf24'
                                                }
                                                strokeWidth={Math.max(0.25, robotWidPx * 0.09)}
                                                strokeLinecap="round"
                                            />

                                            {/* True-scale chassis: 0.30 m length (+X) x 0.26 m width (Y) */}
                                            <rect
                                                x={-robotLenPx / 2}
                                                y={-robotWidPx / 2}
                                                width={robotLenPx}
                                                height={robotWidPx}
                                                rx={robotWidPx * 0.18}
                                                fill={
                                                    robot.pose_status === 'fresh'
                                                        ? '#059669'
                                                        : '#b45309'
                                                }
                                                fillOpacity={
                                                    robot.pose_status === 'fresh'
                                                        ? 0.92
                                                        : 0.75
                                                }
                                                stroke="#ffffff"
                                                strokeWidth={Math.max(0.25, robotWidPx * 0.08)}
                                            />

                                            {/* Direction chevron inside chassis pointing +X */}
                                            <path
                                                d={`
                                                    M ${robotLenPx * 0.34} 0
                                                    L ${-robotLenPx * 0.22} ${-robotWidPx * 0.28}
                                                    L ${-robotLenPx * 0.08} 0
                                                    L ${-robotLenPx * 0.22} ${robotWidPx * 0.28}
                                                    Z
                                                `}
                                                fill="#ffffff"
                                            />
                                        </g>

                                        <text
                                            x={robotLenPx * 0.7}
                                            y={-robotWidPx * 0.45}
                                            fill={
                                                robot.pose_status === 'fresh'
                                                    ? '#34d399'
                                                    : '#fbbf24'
                                            }
                                            fontSize={labelFontSize}
                                            stroke="#0b1220"
                                            strokeWidth={labelStrokeWidth}
                                            paintOrder="stroke"
                                        >
                                            {robot.robot_id} ({robot.pose_status === 'fresh' ? 'LIVE' : 'STALE'})
                                        </text>
                                    </g>
                                )}

                                {/* SIMULATED ROBOT - DEMO MAP ONLY (WHEN NO FRESH LIVE POSE) */}
                                {showDemoRobotMarker && (
                                    <g
                                        transform={`translate(${map.width * 0.5}, ${map.height * 0.7})`}
                                    >
                                        <rect
                                            x={-robotLenPx / 2}
                                            y={-robotWidPx / 2}
                                            width={robotLenPx}
                                            height={robotWidPx}
                                            rx={robotWidPx * 0.18}
                                            fill="#2563eb"
                                            stroke="#ffffff"
                                            strokeWidth={Math.max(0.25, robotWidPx * 0.08)}
                                        />
                                        <text
                                            x={robotLenPx * 0.7}
                                            y={labelFontSize * 0.35}
                                            fill="#60a5fa"
                                            fontSize={labelFontSize}
                                            stroke="#0b1220"
                                            strokeWidth={labelStrokeWidth}
                                            paintOrder="stroke"
                                        >
                                            ROBOT (DEMO)
                                        </text>
                                    </g>
                                )}
                            </svg>
                        </div>
                    </div>

                    <div className="fs-map-details">
                        <span>
                            Map: <strong>{map.map_id}</strong>
                        </span>

                        <span>
                            Size: {map.width} × {map.height} px
                        </span>

                        <span>
                            ESP32 placed: {markers.length}
                        </span>

                        <span>
                            Updated:{' '}
                            {new Date(map.updated_at).toLocaleString('vi-VN')}
                        </span>
                    </div>

                    <p className="fs-map-note">
                        Green dot: Node Online · Orange dot: Node Offline ·
                        Red dots: Live LiDAR obstacles (/scan) ·
                        Emerald arrow: Robot Live (TF2) · Amber dashed arrow: Robot Stale ·
                        Blue arrow: Simulated Demo Robot.
                    </p>
                </>
            )}

            <div className="fs-map-footer">
                <span>Map poll: 3s · Robot poll: 2s</span>
                <span>
                    Robot pose:{' '}
                    {robot
                        ? `${robot.connection_status} · ${robot.pose_status.toUpperCase()} (${formatPoseReason(robot.pose_reason)})`
                        : 'No live data'}
                </span>
            </div>
        </section>
    )
}
