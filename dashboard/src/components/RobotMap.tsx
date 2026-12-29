
import { useCallback, useEffect, useRef, useState, type MouseEvent } from 'react'
import './RobotMap.css'

type NodeInfo = {
    node_id: string
    current_status: string
    map_id?: string | null
    map_x?: number | null
    map_y?: number | null
    map_frame?: string | null
    latest_reading?: {
        temperature_c: number
        humidity_pct: number
        mq2_raw: number
        mq2_voltage?: number | null
        received_at: string
    } | null
    fire_assessment?: {
        state: string
        label: string
        severity: 'normal' | 'warning' | 'danger' | 'uncertain'
        confidence: number
    } | null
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

type RobotControlMode = 'AUTO_NODE_NAV' | 'MANUAL_WASD' | 'AUTO_ALERT_RESPONSE'

type AutoAlertState = {
    enabled: boolean
    standoff_m: number
    cooldown_seconds: number
    trigger_states: string[]
    last_node_id: string | null
    last_state: string | null
    last_dispatched_at: string | null
}

type RobotControlState = {
    control_mode?: RobotControlMode
    estop_active: boolean
    estop_reason: string | null
    estop_updated_at: string | null
    last_command: RobotCommandSummary | null
    auto_alert?: AutoAlertState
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
    onRequestOperatorLogin?: () => void
    onNodesChanged?: () => void
}

// Physical FIRE-SCOUT robot footprint (meters): 30 cm length x 26 cm width
const ROBOT_LENGTH_M = 0.30
const ROBOT_WIDTH_M = 0.26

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
    canControl = true,
    onRequestOperatorLogin,
    onNodesChanged
}: Props) {
    const [map, setMap] = useState<MapData | null>(null)
    const [loading, setLoading] = useState(true)
    const [error, setError] = useState('')
    const [zoom, setZoom] = useState(100)
    const viewportRef = useRef<HTMLDivElement | null>(null)
    const [viewportWidth, setViewportWidth] = useState(960)

    const [robot, setRobot] = useState<RobotLiveState | null>(null)
    const [robotLoading, setRobotLoading] = useState(true)
    const [robotError, setRobotError] = useState('')
    const [showObstacles, setShowObstacles] = useState(true)
    const [nodeOverlayMode, setNodeOverlayMode] = useState<'alerts' | 'full' | 'minimal'>('alerts')

    const [pickGoalMode, setPickGoalMode] = useState(false)
    const [pickInitialPoseMode, setPickInitialPoseMode] = useState(false)
    const [pickWaypointMode, setPickWaypointMode] = useState(false)
    const [placeNodeId, setPlaceNodeId] = useState('')
    const [placeNodeMode, setPlaceNodeMode] = useState(false)
    const [navNodeId, setNavNodeId] = useState('')
    const [standoffM, setStandoffM] = useState(0.1)
    const [autoCooldownS, setAutoCooldownS] = useState(30)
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
            : robot?.control?.control_mode === 'AUTO_ALERT_RESPONSE'
                ? 'AUTO_ALERT_RESPONSE'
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

    useEffect(() => {
        const el = viewportRef.current
        if (!el) return
        const updateWidth = () => {
            const next = Math.max(240, Math.floor(el.getBoundingClientRect().width) - 32)
            setViewportWidth((prev) => (prev === next ? prev : next))
        }
        updateWidth()
        if (typeof ResizeObserver !== 'undefined') {
            const ro = new ResizeObserver(updateWidth)
            ro.observe(el)
            return () => ro.disconnect()
        }
        window.addEventListener('resize', updateWidth)
        return () => window.removeEventListener('resize', updateWidth)
    }, [map?.available])

    const applyZoom = useCallback((nextZoom: number) => {
        const clamped = Math.max(25, Math.min(800, nextZoom))
        const el = viewportRef.current
        if (!el || el.scrollWidth <= 0 || el.scrollHeight <= 0) {
            setZoom(clamped)
            return
        }
        const centerXRatio = (el.scrollLeft + el.clientWidth / 2) / el.scrollWidth
        const centerYRatio = (el.scrollTop + el.clientHeight / 2) / el.scrollHeight
        setZoom(clamped)
        window.requestAnimationFrame(() => {
            const target = viewportRef.current
            if (!target) return
            target.scrollLeft = Math.max(
                0,
                centerXRatio * target.scrollWidth - target.clientWidth / 2
            )
            target.scrollTop = Math.max(
                0,
                centerYRatio * target.scrollHeight - target.clientHeight / 2
            )
        })
    }, [])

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

    // Fit map cleanly inside viewport at 100% zoom, then scale linearly in CSS pixels
    const resolution = map?.available && map.resolution > 0 ? map.resolution : 0.05
    const FIT_MAX_HEIGHT_PX = 560
    const fitBaseWidthPx =
        map?.available && map.width > 0 && map.height > 0
            ? Math.max(
                160,
                Math.round(
                    Math.min(
                        viewportWidth,
                        FIT_MAX_HEIGHT_PX * (map.width / map.height)
                    )
                )
            )
            : 800
    const renderedWidthPx = Math.max(80, Math.round((fitBaseWidthPx * zoom) / 100))
    const canvasWidthStyle = `${renderedWidthPx}px`
    const svgPerCssPx =
        map?.available && renderedWidthPx > 0
            ? map.width / renderedWidthPx
            : 1

    // True physical robot scale (30 cm x 26 cm) with minimum 18px screen visibility floor
    const physRobotLenPx = ROBOT_LENGTH_M / resolution
    const robotLenPx = Math.max(physRobotLenPx, 18 * svgPerCssPx)
    const robotWidPx = robotLenPx * (ROBOT_WIDTH_M / ROBOT_LENGTH_M)
    const robotHeadingRayPx = Math.max(0.15 / resolution, 10 * svgPerCssPx)
    const markerRadius = Math.max(0.08 / resolution, 4.5 * svgPerCssPx)
    const obstacleDotRadius = Math.max(0.025 / resolution, 1.3 * svgPerCssPx)

    // Screen-consistent SVG text sizes (readable & non-overlapping at all map sizes and zooms)
    const labelFontSize = 10.5 * svgPerCssPx
    const labelStrokeWidth = 2.2 * svgPerCssPx
    const robotLabelFontSize = 11.5 * svgPerCssPx
    const robotLabelStrokeWidth = 2.4 * svgPerCssPx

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
    const isAutoAlertMode = controlMode === 'AUTO_ALERT_RESPONSE'
    const alertingNodes = nodes.filter(
        (n) =>
            n.fire_assessment?.state === 'POSSIBLE_FIRE' ||
            n.fire_assessment?.state === 'POSSIBLE_GAS_LEAK'
    )
    const placedNodesCount = nodes.filter(
        (n) => n.map_x != null && n.map_y != null
    ).length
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

    async function switchControlMode(
        nextMode: RobotControlMode,
        forceUpdate = false,
        overrideStandoff?: number,
        overrideCooldown?: number
    ) {
        if (controlBusy || (!forceUpdate && nextMode === controlMode)) return
        releaseAllWasd()
        setPickGoalMode(false)
        setPickInitialPoseMode(false)
        setPickWaypointMode(false)
        setPlaceNodeMode(false)
        const payload: Record<string, unknown> = { mode: nextMode }
        if (nextMode === 'AUTO_ALERT_RESPONSE') {
            payload.standoff_m = overrideStandoff ?? standoffM
            payload.cooldown_seconds = overrideCooldown ?? autoCooldownS
        }
        await postRobotControl('mode', payload)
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
                onNodesChanged?.()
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

    async function removePlacedNode(nodeIdToRemove: string) {
        if (controlBusy || !nodeIdToRemove) return
        setControlBusy(true)
        setControlError('')
        setControlMessage('')
        try {
            const res = await fetch(
                `/api/nodes/${encodeURIComponent(nodeIdToRemove)}/placement`,
                {
                    method: 'DELETE',
                    cache: 'no-store'
                }
            )
            const data = await res.json().catch(() => null)
            if (!res.ok) {
                throw new Error(
                    data?.detail ? String(data.detail) : `HTTP ${res.status}`
                )
            }
            setControlMessage(`Removed ${nodeIdToRemove} from map`)
            onNodesChanged?.()
        } catch (err) {
            setControlError(String(err))
        } finally {
            setControlBusy(false)
        }
    }

    async function clearAllPlacedNodes() {
        if (controlBusy) return
        setControlBusy(true)
        setControlError('')
        setControlMessage('')
        try {
            const res = await fetch('/api/nodes/placements', {
                method: 'DELETE',
                cache: 'no-store'
            })
            const data = await res.json().catch(() => null)
            if (!res.ok) {
                throw new Error(
                    data?.detail ? String(data.detail) : `HTTP ${res.status}`
                )
            }
            setControlMessage(
                `Cleared ${data?.cleared_count ?? 0} placed node(s) from map`
            )
            onNodesChanged?.()
        } catch (err) {
            setControlError(String(err))
        } finally {
            setControlBusy(false)
        }
    }

    const activePlaceNodeId = placeNodeId || nodes[0]?.node_id || ''
    const activePlaceNodeObj = nodes.find((n) => n.node_id === activePlaceNodeId)
    const activePlaceNodeIsPlaced = Boolean(
        activePlaceNodeObj &&
        activePlaceNodeObj.map_x != null &&
        activePlaceNodeObj.map_y != null
    )
    const anyNodePlaced = nodes.some(
        (n) => n.map_x != null && n.map_y != null
    )

    return (
        <section className="card fs-map-panel">
            <div className="fs-map-header">
                <h2>LiDAR / SLAM Map</h2>

                <span className="fs-map-status">
                    {map?.available
                        ? map.source === 'demo'
                            ? 'DEMO MAP'
                            : map.source === 'ros2_live_slam'
                                ? 'LIVE SLAM'
                                : 'ROS MAP'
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
                        {isAutoAlertMode && (
                            <span
                                className={`fs-robot-badge ${
                                    alertingNodes.length > 0 ? 'offline' : 'pose-stale'
                                }`}
                            >
                                {alertingNodes.length > 0
                                    ? `MODE 3: ALERT (${alertingNodes.length})`
                                    : 'MODE 3: AUTO RESPONSE ARMED'}
                            </span>
                        )}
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

                    {robot && robot.pose_reason !== 'ok' && (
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
                            <span>Position (map)</span>
                            <strong>
                                {robot.pose
                                    ? `${robot.pose.x.toFixed(2)}m, ${robot.pose.y.toFixed(2)}m`
                                    : 'Unavailable'}
                            </strong>
                        </div>

                        <div>
                            <span>Heading</span>
                            <strong>
                                {yawDeg != null ? `${yawDeg.toFixed(0)}°` : '--'}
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
                                <span>
                                    Read-only mode (<strong>Viewer</strong>) — sign in as{' '}
                                    <strong>Operator</strong> to drive robot, dispatch
                                    Waypoints, or trigger E-STOP.
                                </span>
                                {onRequestOperatorLogin && (
                                    <button
                                        type="button"
                                        className="fs-btn-ctrl primary"
                                        onClick={onRequestOperatorLogin}
                                    >
                                        Operator Login
                                    </button>
                                )}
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
                                Mode 1: Auto Nav
                            </button>

                            <button
                                type="button"
                                className={`fs-mode-btn ${isManualMode ? 'active-manual' : ''}`}
                                disabled={controlBusy}
                                onClick={() => void switchControlMode('MANUAL_WASD')}
                            >
                                Mode 2: Manual WASD
                            </button>

                            <button
                                type="button"
                                className={`fs-mode-btn ${isAutoAlertMode ? 'active-alert' : ''}`}
                                disabled={controlBusy}
                                onClick={() => void switchControlMode('AUTO_ALERT_RESPONSE')}
                            >
                                Mode 3: Auto Fire/Gas Response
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
                                            <option value={0.0}>0.0 m (Exact node)</option>
                                            <option value={0.1}>0.1 m (Default)</option>
                                            <option value={0.3}>0.3 m</option>
                                            <option value={0.5}>0.5 m</option>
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
                                                command_type: 'NAVIGATE_WAYPOINTS'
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

                                        <button
                                            type="button"
                                            className="fs-btn-ctrl"
                                            disabled={controlBusy || !activePlaceNodeIsPlaced}
                                            onClick={() =>
                                                void removePlacedNode(activePlaceNodeId)
                                            }
                                        >
                                            Remove Node
                                        </button>

                                        <button
                                            type="button"
                                            className="fs-btn-ctrl"
                                            disabled={controlBusy || !anyNodePlaced}
                                            onClick={() => void clearAllPlacedNodes()}
                                        >
                                            Clear All Nodes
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

                    {/* MODE 3: AUTONOMOUS FIRE / GAS ALERT RESPONSE */}
                    {isAutoAlertMode && (
                        <div className="fs-auto-alert-panel">
                            <div className="fs-auto-alert-head">
                                <strong>
                                    Autonomous Alert Response Armed
                                </strong>
                                <span className="muted">
                                    Monitoring {placedNodesCount} placed ESP32 node(s) ·
                                    Triggers on <strong>Possible Fire</strong> or{' '}
                                    <strong>Possible Gas Leak</strong>
                                </span>
                            </div>

                            {alertingNodes.length > 0 ? (
                                <div className="fs-estop-banner">
                                    ACTIVE ALERT:{' '}
                                    {alertingNodes
                                        .map((n) => {
                                            const placed =
                                                n.map_x != null && n.map_y != null
                                            return `${n.node_id} (${n.fire_assessment?.label}${
                                                placed ? '' : ' — NOT ON MAP'
                                            })`
                                        })
                                        .join(', ')}
                                </div>
                            ) : (
                                <p className="muted fs-ctrl-msg">
                                    Standby — robot will automatically navigate and
                                    inspect as soon as any placed node reports Possible
                                    Fire or Possible Gas Leak.
                                </p>
                            )}

                            <div className="fs-robot-controls-row">
                                <label className="fs-inline-field">
                                    Standoff
                                    <select
                                        className="fs-btn-ctrl"
                                        value={
                                            robot?.control?.auto_alert?.standoff_m ??
                                            standoffM
                                        }
                                        disabled={controlBusy}
                                        onChange={(e) => {
                                            const next = Number(e.target.value)
                                            setStandoffM(next)
                                            void switchControlMode(
                                                'AUTO_ALERT_RESPONSE',
                                                true,
                                                next,
                                                undefined
                                            )
                                        }}
                                    >
                                        <option value={0.0}>0.0 m (Exact node)</option>
                                        <option value={0.1}>0.1 m (Default)</option>
                                        <option value={0.3}>0.3 m</option>
                                        <option value={0.5}>0.5 m</option>
                                        <option value={0.6}>0.6 m</option>
                                        <option value={0.8}>0.8 m</option>
                                        <option value={1.0}>1.0 m</option>
                                        <option value={1.2}>1.2 m</option>
                                    </select>
                                </label>

                                <label className="fs-inline-field">
                                    Cooldown
                                    <select
                                        className="fs-btn-ctrl"
                                        value={
                                            robot?.control?.auto_alert?.cooldown_seconds ??
                                            autoCooldownS
                                        }
                                        disabled={controlBusy}
                                        onChange={(e) => {
                                            const next = Number(e.target.value)
                                            setAutoCooldownS(next)
                                            void switchControlMode(
                                                'AUTO_ALERT_RESPONSE',
                                                true,
                                                undefined,
                                                next
                                            )
                                        }}
                                    >
                                        <option value={15}>15 s</option>
                                        <option value={30}>30 s</option>
                                        <option value={60}>60 s</option>
                                    </select>
                                </label>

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
                                    className="fs-btn-ctrl"
                                    disabled={controlBusy || !robot?.is_online}
                                    onClick={() => void postRobotControl('inspect', {})}
                                >
                                    Inspect Here (LiDAR)
                                </button>
                            </div>

                            {robot?.control?.auto_alert?.last_node_id && (
                                <p className="muted fs-ctrl-msg">
                                    Last auto-dispatch:{' '}
                                    <strong>
                                        {robot.control.auto_alert.last_node_id}
                                    </strong>{' '}
                                    ({robot.control.auto_alert.last_state})
                                </p>
                            )}
                        </div>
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
                        Raspberry Pi 5 has not published a map yet.
                    </p>

                    <p className="muted">
                        The dashboard will display the SLAM map automatically
                        once it is received by the FIRE SCOUT server.
                    </p>
                </div>
            )}

            {map?.available && (
                <>
                    <div className="fs-map-toolbar">
                        <span>
                            <strong>{map.map_id}</strong> · {markers.length} node(s)
                        </span>

                        <div className="fs-map-zoom">
                            <button
                                type="button"
                                onClick={() =>
                                    applyZoom(zoom > 200 ? zoom - 50 : zoom - 25)
                                }
                            >
                                −
                            </button>

                            <span>{zoom}%</span>

                            <button
                                type="button"
                                onClick={() =>
                                    applyZoom(zoom >= 200 ? zoom + 50 : zoom + 25)
                                }
                            >
                                +
                            </button>

                            <button
                                type="button"
                                onClick={() => applyZoom(100)}
                            >
                                Fit
                            </button>

                            <button
                                type="button"
                                onClick={() => setShowObstacles((v) => !v)}
                            >
                                {showObstacles ? 'LiDAR: ON' : 'LiDAR: OFF'}
                            </button>

                            <button
                                type="button"
                                onClick={() =>
                                    setNodeOverlayMode((m) =>
                                        m === 'alerts' ? 'full' : m === 'full' ? 'minimal' : 'alerts'
                                    )
                                }
                            >
                                {nodeOverlayMode === 'alerts'
                                    ? 'Map Labels: Alerts'
                                    : nodeOverlayMode === 'full'
                                        ? 'Map Labels: Full'
                                        : 'Map Labels: Minimal'}
                            </button>
                        </div>
                    </div>

                    <div className="fs-map-viewport" ref={viewportRef}>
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

                                {markers.map(({ node, x, y }) => {
                                    const sev = node.fire_assessment?.severity
                                    const isAlert = sev === 'danger' || sev === 'warning'
                                    const dotColor =
                                        sev === 'danger'
                                            ? '#ef4444'
                                            : sev === 'warning'
                                                ? '#f59e0b'
                                                : node.current_status === 'online'
                                                    ? '#22c55e'
                                                    : '#94a3b8'
                                    const shortTag = node.node_id.replace(/^firescout_node_/, 'N')
                                    const showSvgLabel =
                                        nodeOverlayMode === 'minimal' ||
                                        (nodeOverlayMode === 'alerts' && !isAlert)
                                    return (
                                        <g key={node.node_id}>
                                            {isAlert && (
                                                <circle
                                                    cx={x}
                                                    cy={y}
                                                    r={markerRadius * 1.9}
                                                    fill="none"
                                                    stroke={dotColor}
                                                    strokeOpacity={0.65}
                                                    strokeWidth={Math.max(0.25, markerRadius * 0.25)}
                                                />
                                            )}
                                            <circle
                                                cx={x}
                                                cy={y}
                                                r={markerRadius}
                                                fill={dotColor}
                                                stroke="#ffffff"
                                                strokeWidth={Math.max(0.25, markerRadius * 0.25)}
                                            />
                                            {showSvgLabel && (
                                                <text
                                                    x={x + markerRadius * 1.35}
                                                    y={y + labelFontSize * 0.3}
                                                    fill="#e2e8f0"
                                                    fontSize={labelFontSize * 0.85}
                                                    stroke="#0b1220"
                                                    strokeWidth={labelStrokeWidth}
                                                    paintOrder="stroke"
                                                >
                                                    {shortTag}
                                                </text>
                                            )}
                                        </g>
                                    )
                                })}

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
                                                x2={robotLenPx * 0.5 + robotHeadingRayPx}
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
                                            x={robotLenPx * 0.65}
                                            y={-robotWidPx * 0.35}
                                            fill={
                                                robot.pose_status === 'fresh'
                                                    ? '#34d399'
                                                    : '#fbbf24'
                                            }
                                            fontSize={robotLabelFontSize}
                                            stroke="#0b1220"
                                            strokeWidth={robotLabelStrokeWidth}
                                            paintOrder="stroke"
                                        >
                                            {robot.pose_status === 'fresh'
                                                ? robot.robot_id
                                                : `${robot.robot_id} (stale)`}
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
                                            x={robotLenPx * 0.65}
                                            y={robotLabelFontSize * 0.35}
                                            fill="#60a5fa"
                                            fontSize={robotLabelFontSize}
                                            stroke="#0b1220"
                                            strokeWidth={robotLabelStrokeWidth}
                                            paintOrder="stroke"
                                        >
                                            robot (demo)
                                        </text>
                                    </g>
                                )}
                            </svg>

                            {nodeOverlayMode !== 'minimal' && markers.length > 0 && (
                                <div className="fs-node-overlay-layer" aria-label="ESP32 node map alerts">
                                    {markers.map(({ node, x, y }) => {
                                        const assess = node.fire_assessment
                                        const sev = assess?.severity ?? 'uncertain'
                                        const isAlert = sev === 'danger' || sev === 'warning'
                                        if (nodeOverlayMode === 'alerts' && !isAlert) {
                                            return null
                                        }

                                        const leftPct = (x / map.width) * 100
                                        const topPct = (y / map.height) * 100
                                        const alignLeft = leftPct > 65
                                        const reading = node.latest_reading
                                        const shortTag = node.node_id.replace(/^firescout_node_/, 'N')
                                        const mq2V = reading
                                            ? (reading.mq2_voltage != null
                                                ? reading.mq2_voltage
                                                : (reading.mq2_raw / 4095) * 3.3)
                                            : null

                                        return (
                                            <div
                                                key={node.node_id}
                                                className={`fs-map-node-card ${
                                                    nodeOverlayMode === 'alerts' ? 'compact-alert' : ''
                                                } sev-${sev} ${alignLeft ? 'align-left' : 'align-right'}`}
                                                style={{
                                                    left: `${leftPct}%`,
                                                    top: `${topPct}%`
                                                }}
                                            >
                                                <div className="fs-map-node-head">
                                                    <strong>{shortTag}</strong>
                                                    <span className={`fs-map-node-tag sev-${sev}`}>
                                                        {assess?.label ?? 'Uncertain'}
                                                    </span>
                                                </div>
                                                {nodeOverlayMode === 'full' && (
                                                    <div className="fs-map-node-metrics">
                                                        {reading ? (
                                                            <>
                                                                <span>{reading.temperature_c.toFixed(1)}°C</span>
                                                                <span>·</span>
                                                                <span>{reading.humidity_pct.toFixed(0)}%</span>
                                                                <span>·</span>
                                                                <span>{mq2V != null ? `${mq2V.toFixed(2)}V` : '--'}</span>
                                                            </>
                                                        ) : (
                                                            <span>No sensor data</span>
                                                        )}
                                                    </div>
                                                )}
                                            </div>
                                        )
                                    })}
                                </div>
                            )}
                        </div>
                    </div>

                    {markers.length > 0 && (
                        <div className="fs-placed-nodes-strip" aria-label="Placed ESP32 nodes telemetry">
                            {markers.map(({ node }) => {
                                const reading = node.latest_reading
                                const assess = node.fire_assessment
                                const sev = assess?.severity ?? 'uncertain'
                                const shortTag = node.node_id.replace(/^firescout_node_/, 'N')
                                const mq2V = reading
                                    ? (reading.mq2_voltage != null
                                        ? reading.mq2_voltage
                                        : (reading.mq2_raw / 4095) * 3.3)
                                    : null

                                return (
                                    <div key={node.node_id} className={`fs-placed-node-chip sev-${sev}`}>
                                        <strong>{shortTag}</strong>
                                        <span className={`fs-map-node-tag sev-${sev}`}>
                                            {assess?.label ?? 'Uncertain'}
                                        </span>
                                        <span className="fs-placed-node-vals">
                                            {reading
                                                ? `${reading.temperature_c.toFixed(1)}°C · ${reading.humidity_pct.toFixed(0)}% · ${mq2V != null ? `${mq2V.toFixed(2)}V` : '--'}`
                                                : 'No data'}
                                        </span>
                                    </div>
                                )
                            })}
                        </div>
                    )}

                    <div className="fs-map-details">
                        <span>
                            Updated:{' '}
                            {new Date(map.updated_at).toLocaleTimeString('en-GB')}
                        </span>
                    </div>
                </>
            )}
        </section>
    )
}
