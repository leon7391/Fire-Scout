
import { useEffect, useState } from 'react'
import './DemoMissionPanel.css'

type Scenario = 'D1' | 'D2' | 'D3' | 'D4'
type Mode = 'scenario' | 'evidence'
type EdgeState = 'OPEN' | 'RESTRICTED' | 'BLOCKED' | 'UNKNOWN'

type RouteResult = {
    available: boolean
    is_simulated: boolean
    status: string
    map_id: string
    mode: Mode
    selected_route: string | null
    node_path: string[]
    edge_path: string[]
    edge_states: Record<string, EdgeState>
    route_cost_demo: number | null
    disclaimer: string
}

type Mission = {
    mission_id: string
    zone_id: string
    edge_id: string
    status: string
    evidence_status: string
    is_simulated: boolean
    created_at: string
}

type MissionList = {
    count: number
    items: Mission[]
}

const scenarios: { id: Scenario; label: string }[] = [
    { id: 'D1', label: 'OPEN' },
    { id: 'D2', label: 'BLOCKED' },
    { id: 'D3', label: 'UNKNOWN' },
    { id: 'D4', label: 'NO ROUTE' }
]

const colors: Record<EdgeState, string> = {
    OPEN: '#22c55e',
    RESTRICTED: '#f59e0b',
    BLOCKED: '#ef4444',
    UNKNOWN: '#94a3b8'
}

const graphNodes = [
    { id: 'S', x: 35, y: 115 },
    { id: 'A1', x: 150, y: 40 },
    { id: 'A2', x: 350, y: 40 },
    { id: 'B1', x: 150, y: 190 },
    { id: 'B2', x: 350, y: 190 },
    { id: 'E', x: 485, y: 115 }
]

const graphEdges = [
    { id: 'edge_S_A1', from: 'S', to: 'A1' },
    { id: 'edge_A1_A2', from: 'A1', to: 'A2' },
    { id: 'edge_A2_E', from: 'A2', to: 'E' },
    { id: 'edge_S_B1', from: 'S', to: 'B1' },
    { id: 'edge_B1_B2', from: 'B1', to: 'B2' },
    { id: 'edge_B2_E', from: 'B2', to: 'E' }
]

function getNode(id: string) {
    const node = graphNodes.find(item => item.id === id)
    if (!node) throw new Error(`Unknown graph node: ${id}`)
    return node
}

type Props = {
    evidenceRevision: number
}

export default function DemoMissionPanel({
    evidenceRevision
}: Props) {
    const [mode, setMode] = useState<Mode>('scenario')
    const [scenario, setScenario] = useState<Scenario>('D1')

    const [route, setRoute] = useState<RouteResult | null>(null)
    const [missions, setMissions] = useState<Mission[]>([])

    const [loading, setLoading] = useState(true)
    const [routeError, setRouteError] = useState('')
    const [missionError, setMissionError] = useState('')

    useEffect(() => {
        if (evidenceRevision > 0) {
            setMode('evidence')
        }
    }, [evidenceRevision])

    useEffect(() => {
        let active = true

        setRoute(null)
        setLoading(true)
        setRouteError('')

        async function loadRoute() {
            try {
                const params = new URLSearchParams({
                    mode,
                    scenario
                })

                const response = await fetch(
                    `/api/demo/routes/evaluate?${params}`,
                    { cache: 'no-store' }
                )

                if (!response.ok) {
                    throw new Error(`Route API HTTP ${response.status}`)
                }

                const result = (await response.json()) as RouteResult

                if (!result.available) {
                    throw new Error('Spatial model is not available')
                }

                if (!active) return

                setRoute(result)
                setRouteError('')
            } catch (error) {
                if (!active) return

                setRoute(null)
                setRouteError(String(error))
            } finally {
                if (active) setLoading(false)
            }
        }

        void loadRoute()

        const timer = window.setInterval(() => {
            void loadRoute()
        }, 10000)

        return () => {
            active = false
            window.clearInterval(timer)
        }
    }, [mode, scenario, evidenceRevision])

    useEffect(() => {
        let active = true

        async function loadMissions() {
            try {
                const response = await fetch(
                    '/api/demo/missions',
                    { cache: 'no-store' }
                )

                if (!response.ok) {
                    throw new Error(`Mission API HTTP ${response.status}`)
                }

                const result = (await response.json()) as MissionList

                if (!active) return

                setMissions(result.items)
                setMissionError('')
            } catch (error) {
                if (!active) return
                setMissionError(String(error))
            }
        }

        void loadMissions()

        const timer = window.setInterval(() => {
            void loadMissions()
        }, 5000)

        return () => {
            active = false
            window.clearInterval(timer)
        }
    }, [])

    const selectedEdges = new Set(route?.edge_path ?? [])

    const routeDecision = !route
        ? 'NO DATA'
        : route.status === 'NO_VERIFIED_ROUTE'
            ? 'NO VERIFIED ROUTE'
            : route.selected_route
                ? `ROUTE ${route.selected_route}`
                : 'ROUTE SELECTED'

    function resetDemo() {
        setMode('scenario')
        setScenario('D1')
    }

    return (
        <section className="card fs-demo">
            <div className="fs-demo-header">
                <div>
                    <h2>Mission & Route Decision Engine</h2>
                    <p className="muted">
                        FIRE SCOUT — Backend Route Evaluation
                    </p>
                </div>

                <span className="fs-demo-label">
                    SIMULATION ONLY
                </span>
            </div>

            <h3>Evaluation Mode</h3>

            <div className="fs-demo-buttons">
                <button
                    type="button"
                    className={mode === 'scenario' ? 'active' : ''}
                    onClick={() => setMode('scenario')}
                >
                    Scenario D1–D4
                </button>

                <button
                    type="button"
                    className={mode === 'evidence' ? 'active' : ''}
                    onClick={() => setMode('evidence')}
                >
                    CP5 Evidence
                </button>
            </div>

            {mode === 'scenario' && (
                <>
                    <h3>Test Scenarios</h3>

                    <div className="fs-demo-buttons">
                        {scenarios.map(item => (
                            <button
                                key={item.id}
                                type="button"
                                className={
                                    scenario === item.id ? 'active' : ''
                                }
                                onClick={() => setScenario(item.id)}
                            >
                                {item.id} — {item.label}
                            </button>
                        ))}
                    </div>
                </>
            )}

            {loading && (
                <p className="muted">Loading route decision...</p>
            )}

            {routeError && (
                <div className="error">{routeError}</div>
            )}

            <div className="fs-demo-graph">
                <svg
                    viewBox="0 0 520 230"
                    role="img"
                    aria-label="FIRE SCOUT backend route graph"
                >
                    {graphEdges.map(edge => {
                        const a = getNode(edge.from)
                        const b = getNode(edge.to)

                        const state =
                            route?.edge_states[edge.id] ?? 'UNKNOWN'

                        const selected = selectedEdges.has(edge.id)

                        return (
                            <g key={edge.id}>
                                {selected && (
                                    <line
                                        x1={a.x}
                                        y1={a.y}
                                        x2={b.x}
                                        y2={b.y}
                                        stroke="#38bdf8"
                                        strokeWidth="14"
                                        opacity="0.55"
                                    />
                                )}

                                <line
                                    x1={a.x}
                                    y1={a.y}
                                    x2={b.x}
                                    y2={b.y}
                                    stroke={colors[state]}
                                    strokeWidth="6"
                                    strokeDasharray={
                                        state === 'UNKNOWN' ? '10 8' : undefined
                                    }
                                />
                            </g>
                        )
                    })}

                    {graphNodes.map(node => (
                        <g key={node.id}>
                            <circle
                                cx={node.x}
                                cy={node.y}
                                r="15"
                                fill="#1e293b"
                                stroke="#e2e8f0"
                                strokeWidth="2"
                            />

                            <text
                                x={node.x}
                                y={node.y + 4}
                                textAnchor="middle"
                                fontSize="12"
                                fill="#ffffff"
                            >
                                {node.id}
                            </text>
                        </g>
                    ))}

                    <text
                        x="250" y="18"
                        fill="#cbd5e1"
                        fontSize="13"
                        textAnchor="middle"
                    >
                        Route A
                    </text>

                    <text
                        x="250" y="224"
                        fill="#cbd5e1"
                        fontSize="13"
                        textAnchor="middle"
                    >
                        Route B
                    </text>
                </svg>
            </div>

            <p className="muted">
                Green: OPEN · Yellow: RESTRICTED · Red: BLOCKED
                · Gray dashed: UNKNOWN · Blue highlight: selected path
            </p>

            <div className="fs-demo-result">
                <div>
                    <span>Data Source</span>
                    <strong>
                        {mode === 'scenario'
                            ? `Scenario ${scenario}`
                            : 'CP5 Evidence DB'}
                    </strong>
                </div>

                <div>
                    <span>Route Decision</span>
                    <strong>{routeDecision}</strong>
                </div>

                <div>
                    <span>Map ID</span>
                    <strong>{route?.map_id ?? '--'}</strong>
                </div>

                <div>
                    <span>Route Cost (DEMO)</span>
                    <strong>
                        {route?.route_cost_demo == null
                            ? '--'
                            : route.route_cost_demo.toFixed(3)}
                    </strong>
                </div>

                <div>
                    <span>Node Path</span>
                    <strong>
                        {route?.node_path.length
                            ? route.node_path.join(' → ')
                            : 'None'}
                    </strong>
                </div>

                <div>
                    <span>Decision Status</span>
                    <strong>{route?.status ?? 'WAITING'}</strong>
                </div>
            </div>

            <h3>Recent Demo Missions</h3>

            {missionError && (
                <div className="error">{missionError}</div>
            )}

            {!missionError && missions.length === 0 && (
                <p className="muted">No demo missions recorded.</p>
            )}

            <div className="fs-demo-result">
                {missions.slice(0, 6).map(mission => (
                    <div key={mission.mission_id}>
                        <span>{mission.mission_id}</span>
                        <strong>{mission.status}</strong>
                        <span>
                            {mission.zone_id} · {mission.edge_id}
                        </span>
                        <span>
                            Evidence: {mission.evidence_status}
                        </span>
                    </div>
                ))}
            </div>

            <p className="fs-demo-disclaimer">
                Research simulation only. Route decisions are not
                approved for real evacuation. Evidence mode excludes
                blocked, unknown, stale, or insufficiently supported
                edges from route selection.
            </p>

            <button
                type="button"
                className="fs-demo-reset"
                onClick={resetDemo}
            >
                Reset Scenario
            </button>
        </section>
    )
}
