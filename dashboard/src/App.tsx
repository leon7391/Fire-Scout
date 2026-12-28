import { useEffect, useState } from 'react'

import {
  CartesianGrid,
  Line,
  LineChart,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts'

import NodeOverview from './components/NodeOverview'
import EventMonitoring from './components/EventMonitoring'
import RobotMap from './components/RobotMap'
import './index.css'
import DemoMissionPanel from './components/DemoMissionPanel'
import DemoMissionWorkflow from './components/DemoMissionWorkflow'
import DemoIncidentPanel from './components/DemoIncidentPanel'
import GuidancePanel from './components/GuidancePanel'
import FireAssessmentPanel, {
  type FireAssessment,
} from './components/FireAssessmentPanel'
import LoginScreen, { type AuthUser } from './components/LoginScreen'

type NodeInfo = {
  node_id: string
  mqtt_node: string
  status: string
  current_status: string
  last_seen: string | null
  connection_status: string
  sensor_health: string
  telemetry_status: string
  map_id?: string | null
  map_x?: number | null
  map_y?: number | null
  map_frame?: string | null
}

type Reading = {
  id: number
  received_at: string
  node_id: string
  temperature_c: number
  humidity_pct: number
  mq2_raw: number
  mq2_voltage?: number | null
}

type Overview = {
  total_nodes: number
  online_nodes: number
  offline_nodes: number
  unknown_nodes: number
  total_readings: number
}

type SensorKey = 'temperature_c' | 'humidity_pct' | 'mq2_raw'
type TabId = 'robot' | 'sensors' | 'events' | 'simulation'

async function getJSON<T>(url: string): Promise<T> {
  const response = await fetch(url)

  if (!response.ok) {
    throw new Error(`${url}: HTTP ${response.status}`)
  }

  const contentType = response.headers.get('content-type') || ''

  if (!contentType.includes('application/json')) {
    throw new Error(`${url}: API returned HTML or non-JSON response`)
  }

  return (await response.json()) as T
}

function formatTime(value?: string | null): string {
  if (!value) {
    return 'Chưa có dữ liệu'
  }

  const date = new Date(value)

  if (Number.isNaN(date.getTime())) {
    return value
  }

  return date.toLocaleString('vi-VN')
}

function MetricCard({
  label,
  value,
  unit,
}: {
  label: string
  value: string
  unit: string
}) {
  return (
    <div className="metric">
      <span className="muted">{label}</span>
      <strong>{value}</strong>
      <span className="muted">{unit}</span>
    </div>
  )
}

function SensorChart({
  data,
  field,
  title,
  color,
}: {
  data: Reading[]
  field: SensorKey
  title: string
  color: string
}) {
  return (
    <section className="card chart-card">
      <h3>{title}</h3>

      {data.length === 0 ? (
        <p className="muted">Chưa có dữ liệu lịch sử</p>
      ) : (
        <div className="chart">
          <ResponsiveContainer width="100%" height="100%">
            <LineChart data={data}>
              <CartesianGrid strokeDasharray="3 3" stroke="#262b35" />

              <XAxis
                dataKey="received_at"
                stroke="#6f7787"
                fontSize={11}
                minTickGap={30}
                tickFormatter={(value: string) =>
                  new Date(value).toLocaleTimeString('vi-VN')
                }
              />

              <YAxis
                stroke="#6f7787"
                fontSize={11}
                width={44}
                domain={['auto', 'auto']}
              />

              <Tooltip
                contentStyle={{
                  background: '#181b21',
                  border: '1px solid #353c4a',
                  borderRadius: 6,
                  fontSize: 12,
                  color: '#eceef2',
                }}
                labelStyle={{ color: '#a0a7b5', marginBottom: 4 }}
                labelFormatter={(value) => formatTime(String(value))}
              />

              <Line
                type="monotone"
                dataKey={field}
                stroke={color}
                strokeWidth={1.8}
                dot={false}
                isAnimationActive={false}
              />
            </LineChart>
          </ResponsiveContainer>
        </div>
      )}
    </section>
  )
}

export default function App() {
  const [authLoading, setAuthLoading] = useState(true)
  const [authRequired, setAuthRequired] = useState(true)
  const [user, setUser] = useState<AuthUser | null>(null)

  const [activeTab, setActiveTab] = useState<TabId>('robot')
  const [nodes, setNodes] = useState<NodeInfo[]>([])
  const [overview, setOverview] = useState<Overview | null>(null)
  const [selectedNode, setSelectedNode] = useState<string>('')
  const [latest, setLatest] = useState<Reading | null>(null)
  const [history, setHistory] = useState<Reading[]>([])
  const [assessment, setAssessment] = useState<FireAssessment | null>(null)
  const [error, setError] = useState<string>('')
  const [readingError, setReadingError] = useState<string>('')
  const [selectedDemoMissionId, setSelectedDemoMissionId] = useState<
    string | null
  >(null)
  const [evidenceRevision, setEvidenceRevision] = useState(0)

  useEffect(() => {
    let active = true
    async function checkSession() {
      try {
        const res = await fetch('/api/auth/me', {
          cache: 'no-store',
          credentials: 'same-origin',
        })
        if (!res.ok) {
          throw new Error(`HTTP ${res.status}`)
        }
        const data = (await res.json()) as {
          authenticated: boolean
          auth_required: boolean
          user: AuthUser | null
        }
        if (!active) return
        setAuthRequired(Boolean(data.auth_required))
        setUser(data.authenticated ? data.user : null)
      } catch {
        if (!active) return
        setAuthRequired(true)
        setUser(null)
      } finally {
        if (active) setAuthLoading(false)
      }
    }
    void checkSession()
    return () => {
      active = false
    }
  }, [])

  async function handleLogout() {
    try {
      await fetch('/api/auth/logout', {
        method: 'POST',
        credentials: 'same-origin',
      })
    } finally {
      setUser(null)
      setNodes([])
      setOverview(null)
      setLatest(null)
      setHistory([])
      setAssessment(null)
    }
  }

  const canLoadData = !authLoading && (!authRequired || user !== null)
  const canControl = !authRequired || Boolean(user?.can_control)

  useEffect(() => {
    if (!canLoadData) return
    let active = true

    async function loadNodes() {
      try {
        const [nodeData, overviewData] = await Promise.all([
          getJSON<NodeInfo[]>('/api/nodes'),
          getJSON<Overview>('/api/overview'),
        ])

        if (!active) return

        setNodes(nodeData)
        setOverview(overviewData)

        setSelectedNode((previous) => {
          const exists = nodeData.some((node) => node.node_id === previous)
          return exists ? previous : (nodeData[0]?.node_id ?? '')
        })

        setError('')
      } catch (err) {
        if (!active) return
        const msg = String(err)
        if (msg.includes('HTTP 401')) {
          setUser(null)
          return
        }
        setError(`Không kết nối được FastAPI: ${msg}`)
      }
    }

    void loadNodes()
    const timer = setInterval(() => {
      void loadNodes()
    }, 2000)

    return () => {
      active = false
      clearInterval(timer)
    }
  }, [canLoadData])

  useEffect(() => {
    if (!canLoadData || !selectedNode) {
      setLatest(null)
      setHistory([])
      setAssessment(null)
      setReadingError('')
      return
    }

    let active = true

    setLatest(null)
    setHistory([])
    setAssessment(null)
    setReadingError('')

    async function loadReadings() {
      const nodeId = encodeURIComponent(selectedNode)

      try {
        const [latestResult, historyResult, assessmentResult] =
          await Promise.all([
            fetch(`/api/nodes/${nodeId}/latest`),
            getJSON<Reading[]>(`/api/nodes/${nodeId}/history?limit=100`),
            getJSON<FireAssessment>(
              `/api/nodes/${nodeId}/assessment?limit=20`
            ),
          ])

        if (!active) return

        if (latestResult.status === 404) {
          setLatest(null)
        } else {
          if (!latestResult.ok) {
            throw new Error(`Latest reading: HTTP ${latestResult.status}`)
          }

          const contentType = latestResult.headers.get('content-type') || ''
          if (!contentType.includes('application/json')) {
            throw new Error('Latest reading API returned non-JSON data')
          }

          const latestData = (await latestResult.json()) as Reading
          if (!active) return
          setLatest(latestData)
        }

        setHistory(historyResult)
        setAssessment(assessmentResult)
        setReadingError('')
      } catch (err) {
        if (!active) return
        setReadingError(`Không tải được dữ liệu cảm biến: ${String(err)}`)
      }
    }

    void loadReadings()
    const timer = setInterval(() => {
      void loadReadings()
    }, 2000)

    return () => {
      active = false
      clearInterval(timer)
    }
  }, [canLoadData, selectedNode])

  if (authLoading) {
    return (
      <main className="login-page">
        <p className="muted">Đang kiểm tra phiên đăng nhập...</p>
      </main>
    )
  }

  if (authRequired && !user) {
    return <LoginScreen onSuccess={(loggedInUser) => setUser(loggedInUser)} />
  }

  const currentNode = nodes.find((node) => node.node_id === selectedNode)
  const currentStatus = currentNode?.current_status ?? 'unknown'
  const mq2Voltage = latest
    ? latest.mq2_voltage != null
      ? latest.mq2_voltage
      : (latest.mq2_raw / 4095) * 3.3
    : null

  return (
    <>
      <header className="topbar">
        <div className="topbar-inner">
          <div className="brand">
            <span className={`brand-dot ${error ? 'has-error' : ''}`} />
            <span>FIRE SCOUT</span>
          </div>

          <nav className="nav-tabs" aria-label="Điều hướng chính">
            <button
              type="button"
              className={`nav-tab ${activeTab === 'robot' ? 'active' : ''}`}
              onClick={() => setActiveTab('robot')}
            >
              Robot &amp; Bản đồ
            </button>
            <button
              type="button"
              className={`nav-tab ${activeTab === 'sensors' ? 'active' : ''}`}
              onClick={() => setActiveTab('sensors')}
            >
              Cảm biến &amp; Báo cháy
            </button>
            <button
              type="button"
              className={`nav-tab ${activeTab === 'events' ? 'active' : ''}`}
              onClick={() => setActiveTab('events')}
            >
              Sự kiện
            </button>
            <button
              type="button"
              className={`nav-tab ${activeTab === 'simulation' ? 'active' : ''}`}
              onClick={() => setActiveTab('simulation')}
            >
              Điều phối &amp; Kịch bản
            </button>
          </nav>

          <div className="topbar-meta">
            <span className="meta-chip">
              Node:{' '}
              <strong>
                {overview?.online_nodes ?? 0}/{overview?.total_nodes ?? 0}
              </strong>{' '}
              online
            </span>

            {nodes.length > 0 && (
              <select
                className="node-picker"
                aria-label="Chọn node ESP32"
                value={selectedNode}
                onChange={(e) => setSelectedNode(e.target.value)}
              >
                {nodes.map((node) => (
                  <option key={node.node_id} value={node.node_id}>
                    {node.node_id}
                  </option>
                ))}
              </select>
            )}

            {user && (
              <div className="user-pill">
                <span className={`role-tag role-${user.role}`}>
                  {user.role === 'operator' ? 'Operator' : 'Viewer'}
                </span>
                <button
                  type="button"
                  className="logout-btn"
                  onClick={() => void handleLogout()}
                >
                  Đăng xuất
                </button>
              </div>
            )}
          </div>
        </div>
      </header>

      <main className="app">
        {error && <div className="error">{error}</div>}

        {activeTab === 'robot' && (
          <div className="workspace-stack">
            <div className="sensor-strip">
              <div className="sensor-strip-left">
                <div className="strip-item">
                  <span>Node</span>
                  <strong>{selectedNode || '--'}</strong>
                </div>
                <div className="strip-item">
                  <span>Nhiệt độ</span>
                  <strong>
                    {latest ? `${latest.temperature_c.toFixed(1)} °C` : '--'}
                  </strong>
                </div>
                <div className="strip-item">
                  <span>Độ ẩm</span>
                  <strong>
                    {latest ? `${latest.humidity_pct.toFixed(1)} %` : '--'}
                  </strong>
                </div>
                <div className="strip-item">
                  <span>MQ-2</span>
                  <strong>
                    {mq2Voltage != null ? `${mq2Voltage.toFixed(3)} V` : '--'}
                  </strong>
                </div>
                {assessment && (
                  <span className={`strip-state sev-${assessment.severity}`}>
                    {assessment.label}
                  </span>
                )}
              </div>

              <button
                type="button"
                className="strip-link"
                onClick={() => setActiveTab('sensors')}
              >
                Chi tiết cảm biến →
              </button>
            </div>

            <RobotMap nodes={nodes} canControl={canControl} />
          </div>
        )}

        {activeTab === 'sensors' && (
          <div className="workspace-stack">
            <section className="card">
              <div className="node-heading">
                <div>
                  <h2>{selectedNode || 'Chưa chọn node'}</h2>
                  <p className="muted">
                    Cập nhật lần cuối: {formatTime(currentNode?.last_seen)}
                  </p>
                </div>

                <span
                  className={`status ${
                    currentStatus === 'online' ? 'online' : 'offline'
                  }`}
                >
                  {currentStatus.toUpperCase()}
                </span>
              </div>

              <div className="sensor-grid">
                <MetricCard
                  label="Nhiệt độ (SHT31)"
                  value={latest ? latest.temperature_c.toFixed(2) : '--'}
                  unit="°C"
                />

                <MetricCard
                  label="Độ ẩm (SHT31)"
                  value={latest ? latest.humidity_pct.toFixed(2) : '--'}
                  unit="%"
                />

                <MetricCard
                  label="Điện áp MQ-2"
                  value={mq2Voltage != null ? mq2Voltage.toFixed(3) : '--'}
                  unit="V (ADC 0–3.3 V)"
                />
              </div>

              <p className="muted reading-time">
                Bản ghi gần nhất: {formatTime(latest?.received_at)}
              </p>

              {currentNode?.telemetry_status !== 'fresh' && (
                <p className="muted">
                  Dữ liệu cảm biến chưa mới — giá trị hiển thị có thể đã cũ.
                </p>
              )}

              {readingError && <div className="error">{readingError}</div>}
            </section>

            <FireAssessmentPanel
              assessment={assessment}
              nodeId={selectedNode}
            />

            <section className="charts">
              <SensorChart
                data={history}
                field="temperature_c"
                title="Biểu đồ nhiệt độ (°C)"
                color="#e06c75"
              />

              <SensorChart
                data={history}
                field="humidity_pct"
                title="Biểu đồ độ ẩm (%)"
                color="#60a5fa"
              />
            </section>

            <NodeOverview
              nodes={nodes}
              selectedNode={selectedNode}
              onSelectNode={setSelectedNode}
            />
          </div>
        )}

        {activeTab === 'events' && (
          <div className="workspace-stack">
            <EventMonitoring nodes={nodes} />
          </div>
        )}

        {activeTab === 'simulation' && (
          <div className="workspace-stack">
            {!canControl && (
              <div className="readonly-banner">
                Tài khoản <strong>Viewer</strong> chỉ có quyền xem trạng thái
                hiện tại — các nút phát lệnh / ghi kịch bản chỉ dành cho{' '}
                <strong>Operator</strong>.
              </div>
            )}
            <GuidancePanel />

            <DemoIncidentPanel
              onMissionSelected={setSelectedDemoMissionId}
            />

            <DemoMissionWorkflow
              selectedMissionId={selectedDemoMissionId}
              onEvidenceSubmitted={() => {
                setEvidenceRevision((prev) => prev + 1)
              }}
            />

            <DemoMissionPanel evidenceRevision={evidenceRevision} />
          </div>
        )}

        <footer className="app-footer">
          <span>FIRE SCOUT · DUT 2026</span>
          <span>
            FastAPI · Mosquitto MQTT · SQLite ({overview?.total_readings ?? 0}{' '}
            bản ghi)
          </span>
        </footer>
      </main>
    </>
  )
}
