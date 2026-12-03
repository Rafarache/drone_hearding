import { useEffect, useRef, useState } from "react";
import { BarChart3, Table2 } from "lucide-react";
import { api, EntityMetric, label, Run, terminal } from "./types";

type Build = {
  id: string;
  revision: string | null;
  fingerprint: string | null;
  identified: boolean;
};
type Sample = [number, number, number, number, number, boolean];
type EntityStatistics = EntityMetric & {
  index: number;
  closest_goal_distance_m: number;
  closest_fence_distance_m: number;
  max_outside_distance_m: number;
  outside_time_s: number | null;
  series: Sample[];
};
type RunStatistics = {
  elapsed_s: number | null;
  real_duration_s: number | null;
  cow_distance_m: number | null;
  drone_distance_m: number | null;
  cows_at_goal: number | null;
  cows_expected: number;
  missing_entities: string[];
  entities: EntityStatistics[];
};
const runMetrics = {
  elapsed_s: ["Simulation time", "s"],
  real_duration_s: ["Wall time", "s"],
  cow_distance_m: ["Cow travel", "m"],
  drone_distance_m: ["Drone travel", "m"],
  cows_at_goal: ["Cows at goal", ""],
} as const;
const seriesMetrics = {
  1: ["Distance traveled", "m"],
  2: ["Speed", "m/s"],
  3: ["Distance to goal", "m"],
  4: ["Signed distance to fence", "m"],
} as const;
const entityMetrics = [
  ["distance_xy_m", "Travel (m)"],
  ["average_speed_xy_mps", "Avg. speed (m/s)"],
  ["peak_speed_xy_mps", "Peak speed (m/s)"],
  ["final_goal_distance_m", "Final goal distance (m)"],
  ["closest_goal_distance_m", "Closest to goal (m)"],
  ["first_goal_arrival_s", "First goal arrival (s)"],
  ["closest_fence_distance_m", "Closest to fence (m)"],
  ["outside_time_s", "Time outside (s)"],
  ["max_outside_distance_m", "Farthest outside (m)"],
] as const;
const colors = [
  "#236fba",
  "#a44b2d",
  "#16816e",
  "#8056a6",
  "#995100",
  "#276675",
  "#ac4c78",
  "#495875",
];
const maxRuns = colors.length;
const display = (value: number | null | undefined) =>
  value == null || !Number.isFinite(value)
    ? "—"
    : Number(value.toFixed(2)).toString();
const statusLabel = (status: string) =>
  ({ success: "Completed", timed_out: "Time limit" })[status] || status;

function buildLabel(build?: Build) {
  if (!build?.revision) return "Unknown build";
  const revision = build.revision.slice(0, 8);
  if (!build.identified) return `${revision} · unverified`;
  return build.fingerprint
    ? `${revision} · ${build.fingerprint.slice(0, 8)}`
    : revision;
}

function scenarioGroups(runs: Run[]) {
  const names = new Map<string, Set<string>>();
  for (const run of runs) {
    if (!run.scenario_id) continue;
    const ids = names.get(run.scenario.name) || new Set<string>();
    ids.add(run.scenario_id);
    names.set(run.scenario.name, ids);
  }
  const groups = new Map<string, Run[]>();
  for (const run of runs) {
    const ids = names.get(run.scenario.name);
    const key =
      run.scenario_id ||
      (ids?.size === 1 ? [...ids][0] : `name:${run.scenario.name}`);
    const group = groups.get(key) || [];
    group.push(run);
    groups.set(key, group);
  }
  return groups;
}

function frozenSettings(run: Run) {
  const {
    map,
    goal,
    cows,
    drones,
    speeds,
    duration_s,
    cow_behavior,
    cow_forces,
  } = run.scenario;
  return JSON.stringify([
    map,
    goal,
    cows,
    drones,
    speeds,
    duration_s,
    cow_behavior || "original",
    cow_forces ?? null,
  ]);
}

type Compared = {
  run: Run;
  build?: Build;
  color: string;
  stats?: RunStatistics;
};

function LineChart({
  rows,
  entityKey,
  metric,
  loading,
}: {
  rows: Compared[];
  entityKey: string;
  metric: keyof typeof seriesMetrics;
  loading: boolean;
}) {
  const lines = rows
    .map((row) => ({
      ...row,
      samples:
        row.stats?.entities.find(
          (entity) => `${entity.kind}:${entity.index}` === entityKey,
        )?.series || [],
    }))
    .filter((row) => row.samples.length);
  if (!lines.length)
    return (
      <p className="stats-empty">
        {loading
          ? "Loading recorded trajectories…"
          : "No recorded samples for this entity."}
      </p>
    );
  const samples = lines.flatMap((row) => row.samples);
  const maxT = Math.max(1, ...samples.map((point) => point[0]));
  const min =
    metric === 4 ? Math.min(0, ...samples.map((point) => point[metric])) : 0;
  const peak = Math.max(0, ...samples.map((point) => point[metric]));
  const max = peak === min ? min + 1 : peak;
  const [title, unit] = seriesMetrics[metric];
  const x = (time: number) => 70 + (time / maxT) * 720;
  const y = (value: number) => 242 - ((value - min) / (max - min)) * 206;
  return (
    <svg
      className="stats-line-chart"
      viewBox="0 0 820 282"
      role="img"
      aria-label={`${title} in ${unit} by simulation time`}
    >
      {[0, 1, 2, 3, 4].map((tick) => {
        const value = min + ((max - min) * tick) / 4;
        const time = (maxT * tick) / 4;
        return (
          <g key={tick}>
            <line
              className="stats-gridline"
              x1={70}
              x2={790}
              y1={y(value)}
              y2={y(value)}
            />
            <text x={59} y={y(value) + 4} textAnchor="end">
              {display(value)}
            </text>
            <text x={x(time)} y={259} textAnchor="middle">
              {display(time)}
            </text>
          </g>
        );
      })}
      {metric === 4 && (
        <line
          className="stats-fence-zero"
          x1={70}
          x2={790}
          y1={y(0)}
          y2={y(0)}
        />
      )}
      {lines.map(({ run, color, samples }) => (
        <g key={run.id}>
          <path
            fill="none"
            stroke={color}
            strokeWidth={2.3}
            d={samples
              .map(
                (point, index) =>
                  `${index === 0 || point[5] ? "M" : "L"}${x(point[0])},${y(point[metric])}`,
              )
              .join(" ")}
          />
          <circle
            fill={color}
            cx={x(samples.at(-1)![0])}
            cy={y(samples.at(-1)![metric])}
            r={3}
          />
        </g>
      ))}
      <text x={70} y={20}>
        {title} ({unit})
      </text>
      <text x={430} y={278} textAnchor="middle">
        Simulation time (s)
      </text>
    </svg>
  );
}

function RunBars({
  rows,
  metric,
}: {
  rows: Compared[];
  metric: keyof typeof runMetrics;
}) {
  const max = Math.max(1, ...rows.map(({ stats }) => stats?.[metric] ?? 0));
  const unit = runMetrics[metric][1];
  return (
    <div className="stats-bars" aria-label={runMetrics[metric][0]}>
      {rows.map(({ run, stats, color, build }) => (
        <div className="stats-bar-row" key={run.id}>
          <span>
            <strong>#{run.id.slice(0, 8)}</strong>
            <small>{buildLabel(build)}</small>
          </span>
          <div className="stats-bar-track">
            {stats?.[metric] != null && (
              <div
                style={{
                  width: `${(stats[metric]! / max) * 100}%`,
                  background: color,
                }}
              />
            )}
          </div>
          <strong>
            {display(stats?.[metric])}
            {unit && stats?.[metric] != null ? ` ${unit}` : ""}
          </strong>
        </div>
      ))}
    </div>
  );
}

export function StatisticsPage({
  runs,
  onReplay,
}: {
  runs: Run[];
  onReplay: (id: string) => void;
}) {
  const finished = runs.filter((run) => terminal(run.status));
  const finishedKey = finished.map((run) => run.id).join(",");
  const groups = scenarioGroups(finished);
  const [scenario, setScenario] = useState("");
  const [selection, setSelection] = useState<string[] | null>(null);
  const [view, setView] = useState<"charts" | "table">("charts");
  const [entity, setEntity] = useState("run");
  const [metric, setMetric] = useState<keyof typeof runMetrics>("elapsed_s");
  const [series, setSeries] = useState<keyof typeof seriesMetrics>(3);
  const [builds, setBuilds] = useState<Record<string, Build> | null>(null);
  const [data, setData] = useState<Record<string, RunStatistics>>({});
  const loadedRuns = useRef(new Set<string>());
  const [errors, setErrors] = useState<Record<string, string>>({});
  const [retry, setRetry] = useState(0);
  const [buildError, setBuildError] = useState("");
  const scenarioKey = groups.has(scenario)
    ? scenario
    : groups.keys().next().value || "";
  const candidates = groups.get(scenarioKey) || [];

  useEffect(() => {
    if (!finishedKey) return;
    const controller = new AbortController();
    api<Record<string, Build>>("/statistics/builds", {
      signal: controller.signal,
    })
      .then((value) => {
        setBuilds(value);
        setBuildError("");
      })
      .catch((error: Error) => {
        if (!controller.signal.aborted) setBuildError(error.message);
      });
    return () => controller.abort();
  }, [finishedKey]);

  const byBuild = new Map<string, Run[]>();
  for (const run of candidates) {
    const key = builds?.[run.id]?.id || run.id;
    byBuild.set(key, [...(byBuild.get(key) || []), run]);
  }
  const defaults = [...byBuild.values()]
    .slice(0, 4)
    .map(
      (items) => (items.find((run) => run.status === "success") || items[0]).id,
    );
  const selected = selection ?? (builds || buildError ? defaults : []);
  const rows: Compared[] = candidates
    .filter((run) => selected.includes(run.id))
    .map((run, index) => ({
      run,
      build: builds?.[run.id],
      color: colors[index],
      stats: data[run.id],
    }));
  const selectionKey = rows.map(({ run }) => run.id).join(",");
  useEffect(() => {
    if (!selectionKey) return;
    const controller = new AbortController();
    for (const id of selectionKey.split(",")) {
      if (loadedRuns.current.has(id)) continue;
      api<RunStatistics>(`/runs/${id}/statistics`, {
        signal: controller.signal,
      })
        .then((result) => {
          if (controller.signal.aborted) return;
          loadedRuns.current.add(id);
          setData((previous) => ({ ...previous, [id]: result }));
          setErrors((previous) => {
            if (!previous[id]) return previous;
            const next = { ...previous };
            delete next[id];
            return next;
          });
        })
        .catch((error: Error) => {
          if (!controller.signal.aborted) {
            setErrors((previous) => ({ ...previous, [id]: error.message }));
          }
        });
    }
    return () => controller.abort();
  }, [selectionKey, retry]);
  const entityOptions = new Map<string, string>();
  for (const { run } of rows)
    for (const item of run.entities) {
      entityOptions.set(
        `${item.kind}:${item.index}`,
        `${item.kind === "cow" ? "Cow" : "Drone"} ${item.index} (${label(item.name, item.kind)})`,
      );
    }
  const scope = entityOptions.has(entity) ? entity : "run";
  const selectedBuilds = new Map<string, Compared[]>();
  for (const row of rows)
    if (row.build?.identified) {
      selectedBuilds.set(row.build.id, [
        ...(selectedBuilds.get(row.build.id) || []),
        row,
      ]);
    }
  const runKeys = Object.keys(runMetrics) as (keyof typeof runMetrics)[];
  const differentSettings =
    new Set(rows.map(({ run }) => frozenSettings(run))).size > 1;
  const failed = rows.filter(({ run }) => errors[run.id]);
  const noData = rows.filter(({ stats }) => stats && !stats.entities.length);
  const showingBuildAverage = selectedBuilds.size > 0;
  const changeScenario = (key: string) => {
    setScenario(key);
    setSelection(null);
    setEntity("run");
  };
  const runName = (row: Compared) => (
    <button
      type="button"
      className="stats-run-link"
      onClick={() => onReplay(row.run.id)}
    >
      <i style={{ background: row.color }} />#{row.run.id.slice(0, 8)}
    </button>
  );
  const entityFor = (row: Compared) =>
    row.stats?.entities.find((item) => `${item.kind}:${item.index}` === scope);

  if (!finished.length)
    return (
      <section className="welcome">
        <BarChart3 size={34} />
        <h2>No finished runs yet</h2>
        <p>Run a scenario to compare its recorded results here.</p>
      </section>
    );

  return (
    <section className="statistics-page">
      <div className="stats-panel stats-controls">
        <label>
          Scenario
          <select
            value={scenarioKey}
            onChange={(event) => changeScenario(event.target.value)}
          >
            {[...groups].map(([id, items]) => (
              <option key={id} value={id}>
                {items[0].scenario.name} ({items.length})
              </option>
            ))}
          </select>
        </label>
        <details className="stats-picker">
          <summary>
            Compare runs · {rows.length}/{maxRuns}
          </summary>
          <div className="stats-picker-list">
            {[...byBuild].map(([key, items]) => (
              <fieldset key={key}>
                <legend>{buildLabel(builds?.[items[0].id])}</legend>
                {items.map((run) => (
                  <label key={run.id}>
                    <input
                      type="checkbox"
                      checked={selected.includes(run.id)}
                      disabled={
                        !selected.includes(run.id) && rows.length >= maxRuns
                      }
                      onChange={() =>
                        setSelection(
                          selected.includes(run.id)
                            ? selected.filter((id) => id !== run.id)
                            : [...selected, run.id],
                        )
                      }
                    />
                    <strong>#{run.id.slice(0, 8)}</strong>
                    <span>
                      {statusLabel(run.status)} ·{" "}
                      {new Date(run.created_at).toLocaleString()}
                    </span>
                  </label>
                ))}
              </fieldset>
            ))}
          </div>
        </details>
        <label>
          Compare
          <select
            value={scope}
            onChange={(event) => setEntity(event.target.value)}
          >
            <option value="run">Run overview</option>
            {[...entityOptions].map(([key, name]) => (
              <option key={key} value={key}>
                {name}
              </option>
            ))}
          </select>
        </label>
        <div className="stats-view-switch" aria-label="Statistics display">
          <button
            type="button"
            aria-pressed={view === "charts"}
            onClick={() => setView("charts")}
          >
            <BarChart3 size={15} /> Charts
          </button>
          <button
            type="button"
            aria-pressed={view === "table"}
            onClick={() => setView("table")}
          >
            <Table2 size={15} /> Table
          </button>
        </div>
      </div>
      {buildError && (
        <p className="stats-note">Build labels unavailable. {buildError}</p>
      )}
      {differentSettings && (
        <p className="stats-note">
          The selected runs have different scenario settings. Differences may
          reflect configuration as well as code.
        </p>
      )}
      {failed.length > 0 && (
        <p className="stats-note" role="alert">
          {failed.length} selected run(s) could not be loaded.{" "}
          <button
            className="text-button"
            onClick={() => {
              setErrors({});
              setRetry((attempt) => attempt + 1);
            }}
          >
            Retry
          </button>
        </p>
      )}
      {noData.length > 0 && (
        <p className="stats-note">
          {noData.length} selected run(s) have no trajectory samples.
        </p>
      )}
      {!rows.length ? (
        <p className="stats-empty">
          {builds || buildError
            ? "Select at least one run to compare."
            : "Loading archived builds…"}
        </p>
      ) : (
        <section className="stats-panel">
          <div className="stats-section-heading">
            <h2>
              {scope === "run" ? "Run comparison" : entityOptions.get(scope)}
            </h2>
            {view === "charts" &&
              (scope === "run" ? (
                <select
                  aria-label="Run metric"
                  value={metric}
                  onChange={(e) => setMetric(e.target.value as typeof metric)}
                >
                  {runKeys.map((key) => (
                    <option key={key} value={key}>
                      {runMetrics[key][0]}
                    </option>
                  ))}
                </select>
              ) : (
                <select
                  aria-label="Entity metric"
                  value={series}
                  onChange={(e) =>
                    setSeries(Number(e.target.value) as typeof series)
                  }
                >
                  {Object.entries(seriesMetrics).map(([key, [name]]) => (
                    <option key={key} value={key}>
                      {name}
                    </option>
                  ))}
                </select>
              ))}
          </div>
          {view === "charts" ? (
            <>
              {scope === "run" ? (
                <RunBars rows={rows} metric={metric} />
              ) : (
                <LineChart
                  rows={rows}
                  entityKey={scope}
                  metric={series}
                  loading={rows.some(
                    ({ run, stats }) => !stats && !errors[run.id],
                  )}
                />
              )}
              <div className="stats-legend">
                {rows.map((row) => (
                  <span key={row.run.id}>
                    {runName(row)} · {buildLabel(row.build)} ·{" "}
                    {statusLabel(row.run.status)}
                    {!row.stats && !errors[row.run.id] ? " · Loading…" : ""}
                  </span>
                ))}
              </div>
              {scope !== "run" && series === 4 && (
                <p className="stats-caption">
                  Negative values are outside the fence. Distance is measured
                  from the entity’s center to the configured fence line.
                </p>
              )}
            </>
          ) : (
            <div className="stats-table-wrap">
              <table className="stats-table">
                <thead>
                  <tr>
                    <th>Run</th>
                    <th>Build</th>
                    <th>Outcome</th>
                    {scope === "run"
                      ? runKeys.map((key) => (
                          <th key={key}>
                            {runMetrics[key][0]}{" "}
                            {runMetrics[key][1] && `(${runMetrics[key][1]})`}
                          </th>
                        ))
                      : entityMetrics
                          .filter(
                            ([key]) =>
                              key !== "first_goal_arrival_s" ||
                              scope.startsWith("cow:"),
                          )
                          .map(([key, name]) => <th key={key}>{name}</th>)}
                    <th>Telemetry</th>
                  </tr>
                </thead>
                <tbody>
                  {rows.map((row) => {
                    const sample = entityFor(row);
                    return (
                      <tr key={row.run.id}>
                        <td>{runName(row)}</td>
                        <td>{buildLabel(row.build)}</td>
                        <td>{statusLabel(row.run.status)}</td>
                        {scope === "run"
                          ? runKeys.map((key) => (
                              <td key={key}>
                                {display(row.stats?.[key])}
                                {key === "cows_at_goal" &&
                                row.stats?.[key] != null
                                  ? ` / ${row.stats.cows_expected}`
                                  : ""}
                              </td>
                            ))
                          : entityMetrics
                              .filter(
                                ([key]) =>
                                  key !== "first_goal_arrival_s" ||
                                  scope.startsWith("cow:"),
                              )
                              .map(([key]) => (
                                <td key={key}>
                                  {display(
                                    !sample?.valid_duration_s &&
                                      (key === "distance_xy_m" ||
                                        key === "average_speed_xy_mps")
                                      ? null
                                      : sample?.[key],
                                  )}
                                </td>
                              ))}
                        <td>
                          {!row.stats
                            ? errors[row.run.id]
                              ? "Unavailable"
                              : "Loading…"
                            : scope !== "run" && !sample
                              ? "Missing entity"
                              : (
                                    scope === "run"
                                      ? row.stats.missing_entities.length > 0 ||
                                        row.stats.entities.some(
                                          (item) => item.incomplete,
                                        )
                                      : sample?.incomplete
                                  )
                                ? "Partial"
                                : "Recorded"}
                        </td>
                      </tr>
                    );
                  })}
                </tbody>
              </table>
            </div>
          )}
        </section>
      )}
      {view === "table" && scope === "run" && showingBuildAverage && (
        <section className="stats-panel">
          <div className="stats-section-heading">
            <h2>Build averages for selected runs</h2>
          </div>
          <div className="stats-table-wrap">
            <table className="stats-table">
              <thead>
                <tr>
                  <th>Build</th>
                  <th>Runs</th>
                  <th>Completed</th>
                  {runKeys.map((key) => (
                    <th key={key}>
                      {runMetrics[key][0]}{" "}
                      {runMetrics[key][1] && `(${runMetrics[key][1]})`}
                    </th>
                  ))}
                </tr>
              </thead>
              <tbody>
                {[...selectedBuilds].map(([key, items]) => (
                  <tr key={key}>
                    <td>{buildLabel(items[0].build)}</td>
                    <td>{items.length}</td>
                    <td>
                      {
                        items.filter(({ run }) => run.status === "success")
                          .length
                      }{" "}
                      / {items.length}
                    </td>
                    {runKeys.map((metricKey) => {
                      const values = items
                        .map(({ stats }) => stats?.[metricKey])
                        .filter((value): value is number => value != null);
                      return (
                        <td
                          key={metricKey}
                          title={`${values.length} runs with data`}
                        >
                          {display(
                            values.length
                              ? values.reduce((a, b) => a + b, 0) /
                                  values.length
                              : null,
                          )}
                        </td>
                      );
                    })}
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        </section>
      )}
      {rows.length > 0 && (
        <p className="stats-caption">
          Distances and speeds are horizontal. Time-limit and cancelled runs may
          contain partial trajectories. A dash means the value is unavailable or
          the cow never reached the goal.
        </p>
      )}
    </section>
  );
}
