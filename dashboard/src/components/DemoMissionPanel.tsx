
import { useState } from 'react'
import './DemoMissionPanel.css'

type ScenarioId = 'D1' | 'D2' | 'D3' | 'D4'
type EdgeState = 'OPEN' | 'BLOCKED' | 'UNKNOWN'

type Scenario = {
    name: string
    edgeA: EdgeState
    edgeB: EdgeState
    route: 'A' | 'B' | null
    verification: string
    description: string
}

const SCENARIOS: Record<ScenarioId, Scenario> = {
    D1: {
        name: 'OPEN',
        edgeA: 'OPEN',
        edgeB: 'OPEN',
        route: 'A',
        verification: 'Accepted',
        description: 'Both routes are open. Select Route A.'
    },
    D2: {
        name: 'BLOCKED',
        edgeA: 'BLOCKED',
        edgeB: 'OPEN',
        route: 'B',
        verification: 'Accepted',
        description: 'Route A is blocked. Select alternative B.'
    },
    D3: {
        name: 'UNKNOWN',
        edgeA: 'UNKNOWN',
        edgeB: 'OPEN',
        route: 'B',
        verification: 'Insufficient evidence for A',
        description: 'Route A cannot be verified. Use Route B.'
    },
    D4: {
        name: 'NO ROUTE',
        edgeA: 'BLOCKED',
        edgeB: 'BLOCKED',
        route: null,
        verification: 'No admissible route',
        description: 'All candidate routes are excluded.'
    }
}

const EDGE_COLORS: Record<EdgeState, string> = {
    OPEN: '#22c55e',
    BLOCKED: '#ef4444',
    UNKNOWN: '#94a3b8'
}

export default function DemoMissionPanel() {
    const [selected, setSelected] = useState<ScenarioId>('D1')
    const scenario = SCENARIOS[selected]

    const routeA = '35,115 150,40 350,40 485,115'
    const routeB = '35,115 150,190 350,190 485,115'

    return (
        <section className="card fs-demo">
            <div className="fs-demo-header">
                <div>
                    <h2>Mission & Route Verification</h2>
                    <p className="muted">
                        FIRE SCOUT Research Demonstration
                    </p>
                </div>
                <span className="fs-demo-label">
                    SIMULATION ONLY
                </span>
            </div>

            <div className="fs-demo-buttons">
                {(Object.keys(SCENARIOS) as ScenarioId[]).map(
                    (id) => (
                        <button
                            key={id}
                            type="button"
                            className={selected === id ? 'active' : ''}
                            onClick={() => setSelected(id)}
                        >
                            {id} — {SCENARIOS[id].name}
                        </button>
                    )
                )}
            </div>

            <div className="fs-demo-graph">
                <svg
                    viewBox="0 0 520 230"
                    role="img"
                    aria-label="Simulated route graph"
                >
                    <polyline
                        points={routeA}
                        fill="none"
                        stroke="#475569"
                        strokeWidth="5"
                    />
                    <polyline
                        points={routeB}
                        fill="none"
                        stroke="#475569"
                        strokeWidth="5"
                    />

                    {scenario.route === 'A' && (
                        <polyline
                            points={routeA}
                            fill="none"
                            stroke="#38bdf8"
                            strokeWidth="9"
                            opacity="0.55"
                        />
                    )}

                    {scenario.route === 'B' && (
                        <polyline
                            points={routeB}
                            fill="none"
                            stroke="#38bdf8"
                            strokeWidth="9"
                            opacity="0.55"
                        />
                    )}

                    <line
                        x1="150" y1="40" x2="350" y2="40"
                        stroke={EDGE_COLORS[scenario.edgeA]}
                        strokeWidth="7"
                        strokeDasharray={
                            scenario.edgeA === 'UNKNOWN'
                                ? '12 8'
                                : undefined
                        }
                    />

                    <line
                        x1="150" y1="190" x2="350" y2="190"
                        stroke={EDGE_COLORS[scenario.edgeB]}
                        strokeWidth="7"
                    />

                    {[
                        { x: 35, y: 115, label: 'S' },
                        { x: 150, y: 40, label: 'A1' },
                        { x: 350, y: 40, label: 'A2' },
                        { x: 150, y: 190, label: 'B1' },
                        { x: 350, y: 190, label: 'B2' },
                        { x: 485, y: 115, label: 'E' }
                    ].map((node) => (
                        <g key={node.label}>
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
                                fill="#ffffff"
                                fontSize="12"
                                textAnchor="middle"
                            >
                                {node.label}
                            </text>
                        </g>
                    ))}

                    <text
                        x="250"
                        y="20"
                        fill="#cbd5e1"
                        fontSize="13"
                        textAnchor="middle"
                    >
                        Route A
                    </text>

                    <text
                        x="250"
                        y="222"
                        fill="#cbd5e1"
                        fontSize="13"
                        textAnchor="middle"
                    >
                        Route B
                    </text>
                </svg>
            </div>

            <div className="fs-demo-result">
                <div>
                    <span>Mission ID</span>
                    <strong>DEMO-VERIFY-001</strong>
                </div>

                <div>
                    <span>Inspected Edge</span>
                    <strong>A1–A2</strong>
                </div>

                <div>
                    <span>Evidence A</span>
                    <strong>{scenario.edgeA}</strong>
                </div>

                <div>
                    <span>Evidence B</span>
                    <strong>{scenario.edgeB}</strong>
                </div>

                <div>
                    <span>Verification</span>
                    <strong>{scenario.verification}</strong>
                </div>

                <div>
                    <span>Route Decision</span>
                    <strong>
                        {scenario.route
                            ? `ROUTE ${scenario.route}`
                            : 'NO VERIFIED ROUTE'}
                    </strong>
                </div>
            </div>

            <p className="fs-demo-description">
                {scenario.description}
            </p>

            <p className="fs-demo-disclaimer">
                Simulated evidence and mission result. No robot
                commands are sent. No physical passage has been
                verified by this demonstration.
            </p>

            <button
                type="button"
                className="fs-demo-reset"
                onClick={() => setSelected('D1')}
            >
                Reset Scenario
            </button>
        </section>
    )
}
