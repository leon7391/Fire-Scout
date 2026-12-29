
import { useEffect, useState } from 'react'
import './DemoMissionPanel.css'

type Mission = {
  mission_id: string
  robot_id?: string
  map_id: string
  zone_id: string
  edge_id: string
  observation_pose_id?: string
  status: string
  evidence_status: string
  is_simulated: boolean
  expires_at: string
}

type Evidence = {
  evidence_id: string
  edge_state: string
  confidence: number
  accepted: boolean
  is_simulated: boolean
}

type VerifyResult = {
  mission: Mission
  evidence: Evidence
  message: string
}

async function api<T>(
  path: string,
  method: 'GET' | 'POST' = 'GET',
  payload?: unknown
): Promise<T> {
  const response = await fetch(path, {
    method,
    headers: payload === undefined
      ? undefined
      : { 'Content-Type': 'application/json' },
    body: payload === undefined
      ? undefined
      : JSON.stringify(payload),
    cache: 'no-store'
  })

  const data = await response.json().catch(
    () => ({ detail: 'Invalid API response' })
  )

  if (!response.ok) {
    throw new Error(
      `HTTP ${response.status}: ${typeof data.detail === 'string'
        ? data.detail
        : 'Request failed'
      }`
    )
  }

  return data as T
}
type Props = {
  selectedMissionId: string | null
  onEvidenceSubmitted: () => void
  canControl?: boolean
}
export default function DemoMissionWorkflow({
  selectedMissionId,
  onEvidenceSubmitted,
  canControl = true
}: Props) {
  const [mission, setMission] = useState<Mission | null>(null)
  const [evidence, setEvidence] = useState<Evidence | null>(null)

  const [clearance, setClearance] = useState('1.10')
  const [quality, setQuality] = useState('0.90')

  const [busy, setBusy] = useState(false)
  const [error, setError] = useState('')

  useEffect(() => {
    if (!selectedMissionId) return

    let active = true

    setMission(null)
    setEvidence(null)
    setError('')

    async function loadSelectedMission() {
      try {
        const result = await api<Mission>(
          `/api/demo/missions/${selectedMissionId}`
        )

        if (!active) return

        setMission(result)

      } catch (err) {
        if (!active) return

        setError(
          `Cannot load mission: ${String(err)}`
        )
      }
    }

    void loadSelectedMission()

    return () => {
      active = false
    }
  }, [selectedMissionId])

  async function run(action: () => Promise<void>) {
    if (busy) return

    setBusy(true)
    setError('')

    try {
      await action()
    } catch (err) {
      setError(String(err))
    } finally {
      setBusy(false)
    }
  }

  function createMission() {
    void run(async () => {
      const result = await api<Mission>(
        '/api/demo/missions',
        'POST',
        {
          zone_id: 'zone_01',
          edge_id: 'edge_A1_A2',
          robot_id: 'robot01',
          ttl_seconds: 900
        }
      )

      setMission(result)
      setEvidence(null)
    })
  }

  function startMission() {
    if (!mission) return

    void run(async () => {
      const result = await api<Mission>(
        `/api/demo/missions/${mission.mission_id}/start`,
        'POST'
      )

      setMission(result)
    })
  }

  function verifyMission() {
    if (!mission) return

    void run(async () => {
      const result = await api<VerifyResult>(
        `/api/demo/missions/${mission.mission_id}/verify`,
        'POST',
        {
          mission_id: mission.mission_id,
          robot_id: mission.robot_id ?? 'robot01',
          edge_id: mission.edge_id,
          observation_pose_id:
            mission.observation_pose_id ??
            mission.edge_id.replace(/^edge_/, 'obs_'),
          observed_at: new Date().toISOString(),
          clearance_m:
            clearance === 'none'
              ? null
              : Number(clearance),
          health: 0.96,
          completeness: 0.95,
          agreement: Number(quality)
        }
      )

      setMission(result.mission)
      setEvidence(result.evidence)

      // Notify App that new evidence is available
      onEvidenceSubmitted()
    })
  }

  function refreshMission() {
    if (!mission) return

    void run(async () => {
      const result = await api<Mission>(
        `/api/demo/missions/${mission.mission_id}`
      )

      setMission(result)
    })
  }

  const active = mission?.status === 'PENDING'
    || mission?.status === 'IN_PROGRESS'

  return (
    <section className="card fs-demo">
      <div className="fs-demo-header">
        <div>
          <h2>Demo Mission Workflow</h2>
          <p className="muted">
            Node 01 → Zone 01 → Edge A1–A2
          </p>
        </div>

        <span className="fs-demo-label">
          SIMULATION ONLY
        </span>
      </div>

      <h3>1. Create Mission</h3>

      <div className="fs-demo-buttons">
        <button
          type="button"
          disabled={busy || active || !canControl}
          title={!canControl ? 'Operator login required' : undefined}
          onClick={createMission}
        >
          Create Demo Mission
        </button>

        <button
          type="button"
          disabled={busy || !canControl || mission?.status !== 'PENDING'}
          title={!canControl ? 'Operator login required' : undefined}
          onClick={startMission}
        >
          Start Mission
        </button>

        <button
          type="button"
          disabled={busy || !mission}
          onClick={refreshMission}
        >
          Refresh Status
        </button>
      </div>

      {mission && (
        <div className="fs-demo-result">
          <div>
            <span>Mission ID</span>
            <strong>{mission.mission_id}</strong>
          </div>

          <div>
            <span>Mission Status</span>
            <strong>{mission.status}</strong>
          </div>

          <div>
            <span>Target Edge</span>
            <strong>{mission.edge_id}</strong>
          </div>

          <div>
            <span>Evidence Status</span>
            <strong>{mission.evidence_status}</strong>
          </div>
        </div>
      )}

      <h3>2. Simulate Robot Verification</h3>

      <p className="muted">
        Select synthetic observations for the active mission.
        These are not LiDAR measurements.
      </p>

      <div className="fs-demo-buttons">
        <label>
          Clearance (DEMO)
          <select
            value={clearance}
            onChange={(event) =>
              setClearance(event.target.value)
            }
          >
            <option value="1.10">1.10 m — OPEN</option>
            <option value="0.75">0.75 m — RESTRICTED</option>
            <option value="0.40">0.40 m — BLOCKED</option>
            <option value="none">No measurement — UNKNOWN</option>
          </select>
        </label>

        <label>
          Agreement
          <select
            value={quality}
            onChange={(event) =>
              setQuality(event.target.value)
            }
          >
            <option value="0.90">0.90 — High</option>
            <option value="0.40">0.40 — Low</option>
          </select>
        </label>
      </div>

      <div className="fs-demo-buttons">
        <button
          type="button"
          disabled={busy || !canControl || mission?.status !== 'IN_PROGRESS'}
          title={!canControl ? 'Operator login required' : undefined}
          onClick={verifyMission}
        >
          Submit Simulated Evidence
        </button>
      </div>

      {evidence && (
        <div className="fs-demo-result">
          <div>
            <span>Edge Classification</span>
            <strong>{evidence.edge_state}</strong>
          </div>

          <div>
            <span>Confidence</span>
            <strong>
              {evidence.confidence.toFixed(2)}
            </strong>
          </div>

          <div>
            <span>Evidence Accepted</span>
            <strong>
              {evidence.accepted ? 'YES' : 'NO'}
            </strong>
          </div>
        </div>
      )}

      {error && (
        <div className="error">
          {error}
        </div>
      )}

      <p className="fs-demo-disclaimer">
        Demo only. No real robot commands are sent,
        and the displayed classification is not
        an evacuation safety certification.
      </p>
    </section>
  )
}
