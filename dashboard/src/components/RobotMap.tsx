
import { useEffect, useState, type MouseEvent } from 'react'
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
    updated_at: string | null
}

type RobotControlState = {
    estop_active: boolean
    estop_reason: string | null
    estop_updated_at: string | null
    last_command: RobotCommandSummary | null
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
    control?: RobotControlState
}

type Props = {
    nodes: NodeInfo[]
    robotId?: string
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

export default function RobotMap({
    nodes,
    robotId = 'robot01'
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
    const [goalTarget, setGoalTarget] = useState<{
        x: number
        y: number
        yawDeg: number
    } | null>(null)
    const [controlBusy, setControlBusy] = useState(false)
    const [controlMessage, setControlMessage] = useState('')
    const [controlError, setControlError] = useState('')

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

        const timer = window.setInterval(() => {
            void loadRobot()
        }, 2000)

        return () => {
            active = false
            window.clearInterval(timer)
        }
    }, [robotId])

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

    const markerRadius = map?.available
        ? Math.max(5, Math.min(map.width, map.height) * 0.012)
        : 6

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

    const obstacleDotRadius = map?.available
        ? Math.max(1.8, markerRadius * 0.42)
        : 2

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
    const canDispatchGoal = Boolean(
        !controlBusy &&
        robot?.is_online &&
        robot?.pose_fresh &&
        !estopActive &&
        goalTarget
    )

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

    function handleMapClick(event: MouseEvent<SVGSVGElement>) {
        if (!pickGoalMode || !map?.available) return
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
                    </div>
                )}

                {/* CP10: OPERATOR SAFETY & CONTROL BAR */}
                <div className="fs-robot-controls">
                    <div className="fs-robot-controls-row">
                        <button
                            type="button"
                            className="fs-btn-estop"
                            disabled={controlBusy}
                            onClick={() =>
                                void postRobotControl('estop', {
                                    action: 'STOP',
                                    reason: 'Operator dashboard E-STOP'
                                })
                            }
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
                            onClick={() => setPickGoalMode((v) => !v)}
                        >
                            {pickGoalMode
                                ? 'Click on Map...'
                                : 'Pick Nav2 Goal'}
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
                            Send Nav2 Goal
                        </button>

                        <button
                            type="button"
                            className="fs-btn-ctrl"
                            disabled={controlBusy || !robot?.is_online}
                            onClick={() => void postRobotControl('cancel')}
                        >
                            Cancel Goal
                        </button>
                    </div>

                    {estopActive && (
                        <div className="fs-estop-banner">
                            E-STOP ACTIVE — Robot movement is locked (
                            {robot?.control?.estop_reason ?? 'Operator E-STOP'})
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
                        </div>
                    )}

                    {controlMessage && (
                        <p className="muted fs-ctrl-msg">{controlMessage}</p>
                    )}

                    {controlError && (
                        <div className="error">{controlError}</div>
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
                                    setZoom((v) => Math.min(300, v + 25))
                                }
                            >
                                +
                            </button>

                            <button
                                type="button"
                                onClick={() => setZoom(100)}
                            >
                                Reset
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
                            style={{ width: `${zoom}%` }}
                        >
                            <svg
                                viewBox={`0 0 ${map.width} ${map.height}`}
                                role="img"
                                aria-label="FIRE SCOUT occupancy map"
                                className={pickGoalMode ? 'fs-map-picking' : undefined}
                                onClick={handleMapClick}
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
                                            strokeWidth={markerRadius * 0.3}
                                        />

                                        <text
                                            x={x + markerRadius * 1.5}
                                            y={y - markerRadius}
                                            fill="#38bdf8"
                                            fontSize={markerRadius * 2}
                                            stroke="#0b1220"
                                            strokeWidth="2"
                                            paintOrder="stroke"
                                        >
                                            {node.node_id}
                                        </text>
                                    </g>
                                ))}

                                {/* SELECTED NAV2 GOAL PIN */}
                                {goalPixel && goalTarget && (
                                    <g
                                        transform={`translate(${goalPixel.x}, ${goalPixel.y})`}
                                    >
                                        <circle
                                            cx={0}
                                            cy={0}
                                            r={markerRadius * 1.6}
                                            fill="rgba(56, 189, 248, 0.25)"
                                            stroke="#38bdf8"
                                            strokeWidth={markerRadius * 0.35}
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
                                                x2={markerRadius * 2.4}
                                                y2={0}
                                                stroke="#38bdf8"
                                                strokeWidth={markerRadius * 0.35}
                                                strokeLinecap="round"
                                            />
                                        </g>
                                        <text
                                            x={markerRadius * 2}
                                            y={markerRadius * 0.5}
                                            fill="#38bdf8"
                                            fontSize={markerRadius * 1.9}
                                            stroke="#0b1220"
                                            strokeWidth="2"
                                            paintOrder="stroke"
                                        >
                                            GOAL
                                        </text>
                                    </g>
                                )}

                                {/* CP8-C: REAL ROBOT LIVE / STALE POSE MARKER */}
                                {showRealRobotMarker && robot && robotAlignment && (
                                    <g
                                        transform={`translate(${robotAlignment.pixel.x}, ${robotAlignment.pixel.y})`}
                                    >
                                        {robot.pose_status === 'stale' && (
                                            <circle
                                                cx={0}
                                                cy={0}
                                                r={markerRadius * 2.3}
                                                fill="none"
                                                stroke="#f59e0b"
                                                strokeWidth={markerRadius * 0.3}
                                                strokeDasharray={`${markerRadius * 0.8} ${markerRadius * 0.5}`}
                                            />
                                        )}

                                        <g transform={`rotate(${robotAlignment.svgAngleDeg})`}>
                                            <line
                                                x1={0}
                                                y1={0}
                                                x2={markerRadius * 2.8}
                                                y2={0}
                                                stroke={
                                                    robot.pose_status === 'fresh'
                                                        ? '#34d399'
                                                        : '#fbbf24'
                                                }
                                                strokeWidth={markerRadius * 0.35}
                                                strokeLinecap="round"
                                            />

                                            <circle
                                                cx={0}
                                                cy={0}
                                                r={markerRadius * 1.6}
                                                fill={
                                                    robot.pose_status === 'fresh'
                                                        ? '#059669'
                                                        : '#b45309'
                                                }
                                                fillOpacity={
                                                    robot.pose_status === 'fresh'
                                                        ? 0.95
                                                        : 0.78
                                                }
                                                stroke="#ffffff"
                                                strokeWidth={markerRadius * 0.32}
                                            />

                                            <path
                                                d={`
                                                    M ${markerRadius * 1.25} 0
                                                    L ${-markerRadius * 0.75} ${-markerRadius * 0.7}
                                                    L ${-markerRadius * 0.45} 0
                                                    L ${-markerRadius * 0.75} ${markerRadius * 0.7}
                                                    Z
                                                `}
                                                fill="#ffffff"
                                            />
                                        </g>

                                        <text
                                            x={markerRadius * 2.2}
                                            y={-markerRadius * 0.6}
                                            fill={
                                                robot.pose_status === 'fresh'
                                                    ? '#34d399'
                                                    : '#fbbf24'
                                            }
                                            fontSize={markerRadius * 2}
                                            stroke="#0b1220"
                                            strokeWidth="2"
                                            paintOrder="stroke"
                                        >
                                            {robot.robot_id} ({robot.pose_status === 'fresh' ? 'LIVE' : 'STALE'})
                                        </text>
                                    </g>
                                )}

                                {/* SIMULATED ROBOT - DEMO MAP ONLY (WHEN NO FRESH LIVE POSE) */}
                                {showDemoRobotMarker && (
                                    <g>
                                        <circle
                                            cx={map.width * 0.5}
                                            cy={map.height * 0.7}
                                            r={markerRadius * 1.7}
                                            fill="#2563eb"
                                            stroke="#ffffff"
                                            strokeWidth={markerRadius * 0.35}
                                        />

                                        <path
                                            d={`
                                                M ${map.width * 0.5}
                                                ${map.height * 0.7 - markerRadius}
                                                l ${markerRadius * 0.6}
                                                ${markerRadius * 1.5}
                                                l ${-markerRadius * 1.2} 0
                                                Z
                                            `}
                                            fill="#ffffff"
                                        />

                                        <text
                                            x={map.width * 0.5 + markerRadius * 2}
                                            y={map.height * 0.7}
                                            fill="#60a5fa"
                                            fontSize={markerRadius * 2}
                                            stroke="#0b1220"
                                            strokeWidth="2"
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
