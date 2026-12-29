
import { useCallback, useEffect, useState } from 'react'
import './DemoIncidentPanel.css'

type AlertType = 'temperature_anomaly' | 'gas_anomaly'

type Incident = {
    incident_id: string
    node_id: string
    zone_id: string
    edge_id: string
    alert_type: AlertType
    mission_id: string
    mission_status: string | null
    evidence_status: string | null
    created_at: string
    is_simulated: boolean
}

type IncidentList = {
    count: number
    items: Incident[]
}

type CreateResult = {
    incident: {
        incident_id: string
        zone_id: string
        edge_id: string
        is_simulated: boolean
    }
    mission: {
        mission_id: string
        status: string
        is_simulated: boolean
    }
}

async function requestJSON<T>(
    url: string,
    options?: RequestInit
): Promise<T> {
    const response = await fetch(url, {
        cache: 'no-store',
        ...options
    })

    const data: unknown = await response
        .json()
        .catch(() => null)

    if (!response.ok) {
        let detail = `HTTP ${response.status}`

        if (
            data &&
            typeof data === 'object' &&
            'detail' in data
        ) {
            detail += `: ${String(data.detail)}`
        }

        throw new Error(detail)
    }

    if (data === null) {
        throw new Error('API returned invalid JSON')
    }

    return data as T
}

type Props = {
    onMissionSelected: (missionId: string) => void
    canControl?: boolean
}
export default function DemoIncidentPanel({
    onMissionSelected,
    canControl = true
}: Props) {
    const [alertType, setAlertType] =
        useState<AlertType>('temperature_anomaly')

    const [incidents, setIncidents] = useState<Incident[]>([])
    const [lastCreated, setLastCreated] =
        useState<CreateResult | null>(null)

    const [busy, setBusy] = useState(false)
    const [error, setError] = useState('')
    const [loading, setLoading] = useState(true)

    const loadIncidents = useCallback(async () => {
        const result = await requestJSON<IncidentList>(
            '/api/demo/incidents'
        )

        setIncidents(result.items)
    }, [])

    useEffect(() => {
        let active = true

        async function refresh() {
            try {
                const result = await requestJSON<IncidentList>(
                    '/api/demo/incidents'
                )

                if (active) {
                    setIncidents(result.items)
                }
            } catch (err) {
                if (active) setError(String(err))
            } finally {
                if (active) setLoading(false)
            }
        }

        void refresh()

        const timer = window.setInterval(() => {
            void refresh()
        }, 5000)

        return () => {
            active = false
            window.clearInterval(timer)
        }
    }, [])

    async function triggerAlert() {
        if (busy) return

        setBusy(true)
        setError('')
        setLastCreated(null)

        try {
            const result = await requestJSON<CreateResult>(
                '/api/demo/incidents',
                {
                    method: 'POST',
                    headers: {
                        'Content-Type': 'application/json'
                    },
                    body: JSON.stringify({
                        node_id: 'firescout_node_01',
                        alert_type: alertType
                    })
                }
            )

            setLastCreated(result)

            // Use the mission created by the Incident API.
            // Do not create another mission.
            onMissionSelected(result.mission.mission_id)

            await loadIncidents()
        } catch (err) {
            setError(String(err))
        } finally {
            setBusy(false)
        }
    }

    return (
        <section className="card fs-incident">
            <div className="fs-incident-header">
                <div>
                    <h2>Simulated Alert & Incident History</h2>
                    <p className="muted">
                        CP7-D2 — Node to Mission Automation
                    </p>
                </div>
                <span className="fs-demo-label">
                    SIMULATION ONLY
                </span>
            </div>

            <div className="fs-incident-controls">
                <label>
                    Sensor Node
                    <input value="firescout_node_01" disabled />
                </label>

                <label>
                    Alert Type
                    <select
                        value={alertType}
                        disabled={busy}
                        onChange={event =>
                            setAlertType(event.target.value as AlertType)
                        }
                    >
                        <option value="temperature_anomaly">
                            Temperature Anomaly
                        </option>
                        <option value="gas_anomaly">
                            Gas Anomaly
                        </option>
                    </select>
                </label>

                <button
                    type="button"
                    onClick={triggerAlert}
                    disabled={busy || !canControl}
                    title={!canControl ? 'Operator login required' : undefined}
                >
                    {busy ? 'Creating...' : 'Trigger Demo Alert'}
                </button>
            </div>

            {error && (
                <div className="error">{error}</div>
            )}

            {lastCreated && (
                <div className="fs-incident-success">
                    <strong>Demo Incident Created</strong>

                    <p>
                        Incident: {lastCreated.incident.incident_id}
                    </p>
                    <p>
                        Zone: {lastCreated.incident.zone_id}
                    </p>
                    <p>
                        Edge: {lastCreated.incident.edge_id}
                    </p>
                    <p>
                        Mission: {lastCreated.mission.mission_id}
                    </p>
                    <p>
                        Status: {lastCreated.mission.status}
                    </p>
                </div>
            )}

            <div className="fs-incident-section-title">
                <h3>Recent Demo Incidents</h3>
                <span className="muted">
                    Refresh every 5 seconds
                </span>
            </div>

            {loading && <p className="muted">Loading...</p>}

            {!loading && incidents.length === 0 && (
                <p className="muted">
                    No simulated incidents recorded.
                </p>
            )}

            {incidents.length > 0 && (
                <div className="fs-incident-table-wrap">
                    <table className="fs-incident-table">
                        <thead>
                            <tr>
                                <th>Incident</th>
                                <th>Alert</th>
                                <th>Zone</th>
                                <th>Mission</th>
                                <th>Status</th>
                                <th>Evidence</th>
                                <th>Action</th>
                            </tr>
                        </thead>

                        <tbody>
                            {incidents.slice(0, 10).map(item => (
                                <tr key={item.incident_id}>
                                    <td>{item.incident_id}</td>
                                    <td>{item.alert_type}</td>
                                    <td>{item.zone_id}</td>
                                    <td>{item.mission_id}</td>
                                    <td>{item.mission_status ?? 'UNKNOWN'}</td>
                                    <td>
                                        {item.evidence_status ?? 'NOT_VERIFIED'}
                                    </td>
                                    <td>
                                        <button
                                            type="button"
                                            onClick={() => onMissionSelected(item.mission_id)}
                                        >
                                            Select Mission
                                        </button>
                                    </td>
                                </tr>
                            ))}
                        </tbody>
                    </table>
                </div>
            )}

            <p className="fs-demo-disclaimer">
                Demonstration data only. This action does not
                inject readings into the real ESP32 database,
                publish robot commands, or verify a real fire.
            </p>
        </section>
    )
}
