import { test, expect } from "@playwright/test";

test("live map accepts slow responses while run timestamps advance", async ({
  page,
  request,
}) => {
  const scenario = await (await request.get("/api/defaults")).json();
  const started = Date.now();
  let pending = 0,
    searchPending = 0,
    maxPending = 0,
    maxSearchPending = 0,
    completed = 0;
  const errors: string[] = [];
  page.on("pageerror", (error) => errors.push(error.message));
  await page.addInitScript(() => {
    const labels: string[] = [];
    (window as unknown as { mapLabels: string[] }).mapLabels = labels;
    const original = CanvasRenderingContext2D.prototype.fillText;
    CanvasRenderingContext2D.prototype.fillText = function (
      text,
      x,
      y,
      maxWidth,
    ) {
      labels.push(String(text));
      if (maxWidth === undefined) return original.call(this, text, x, y);
      return original.call(this, text, x, y, maxWidth);
    };
  });
  const run = () => ({
    id: "d".repeat(32),
    scenario: {
      ...scenario,
      name: "Slow live map",
      map: { center_x: 10, center_y: 5, width_m: 20, height_m: 12 },
      goal: { ...scenario.goal, x: 10, y: 7 },
    },
    batch_id: "e".repeat(32),
    batch_name: "Browser fixture",
    status: "running",
    created_at: new Date().toISOString(),
    repetition: 1,
    simulation_duration_s: 20 + Math.floor((Date.now() - started) / 1000),
    real_duration_s: 20,
    cancel_requested: false,
    entities: [{ name: "/simple_drone0", kind: "drone", index: 0 }],
  });
  await page.route("**/api/batches", (route) => route.fulfill({ json: [] }));
  await page.route("**/api/runs**", async (route) => {
    const url = new URL(route.request().url());
    if (url.pathname === "/api/runs") return route.fulfill({ json: [run()] });
    if (url.pathname.endsWith("/trajectory")) {
      if (!url.searchParams.has("stride")) {
        pending++;
        maxPending = Math.max(maxPending, pending);
        await new Promise((resolve) => setTimeout(resolve, 1800));
        pending--;
        completed++;
      }
      const t = Number(url.searchParams.get("end") ?? 20);
      return route.fulfill({
        json: {
          frames: [
            {
              t,
              entities: [
                {
                  entity: "/simple_drone0",
                  kind: "drone",
                  x: -2,
                  y: 5.2,
                  z: 1,
                  qx: 0,
                  qy: 0,
                  qz: 0,
                  qw: 1,
                },
              ],
            },
          ],
          detections: [],
        },
      });
    }
    if (url.pathname.endsWith("/search")) {
      searchPending++;
      maxSearchPending = Math.max(maxSearchPending, searchPending);
      await new Promise((resolve) => setTimeout(resolve, 2500));
      searchPending--;
      return route.fulfill({
        json: {
          available: true,
          drones: [
            {
              drone: "/simple_drone0",
              first_t: 0,
              grid: { width: 4, height: 4, resolution: 10, origin: [-20, -20] },
              cells: [[0, 0]],
              goals: [
                {
                  t: 0,
                  goal: {
                    viewpoint: [2, 0],
                    patch_center: [6, 0],
                    strength: 1,
                    patch: [
                      [5, -1],
                      [7, -1],
                      [7, 1],
                      [5, 1],
                    ],
                  },
                },
              ],
            },
          ],
        },
      });
    }
    if (url.pathname.endsWith("/summary"))
      return route.fulfill({
        json: { entities: [], cows_at_goal: 0, missing_entities: [] },
      });
    if (url.pathname.endsWith("/visualizations"))
      return route.fulfill({
        json: {
          available: false,
          settings: scenario.visualization,
          applied: false,
          errors: [],
        },
      });
    return route.fulfill({ json: {} });
  });
  await page.goto("/");
  await expect
    .poll(
      () =>
        page.evaluate(() =>
          (window as unknown as { mapLabels: string[] }).mapLabels.includes(
            "D0",
          ),
        ),
      { timeout: 10000 },
    )
    .toBe(true);
  await expect
    .poll(
      () =>
        page.evaluate(() =>
          (window as unknown as { mapLabels: string[] }).mapLabels.some(
            (label) => label.includes("D0 SEARCH"),
          ),
        ),
      { timeout: 10000 },
    )
    .toBe(true);
  await expect(page.locator(".map-message")).toHaveCount(0);
  await expect(page.getByText("Fence and 4 m flight padding")).toBeVisible();
  const replay = page.getByLabel(
    "Recorded top-down positions of drones, cows, and the goal",
  );
  const pixels = await replay.evaluate((canvas: HTMLCanvasElement) => {
    const box = canvas.getBoundingClientRect();
    const scale = Math.min((box.width - 72) / 28, (box.height - 72) / 20);
    const centerX = box.width / 2;
    const centerY = box.height / 2;
    const dpr = canvas.width / box.width;
    const pixel = (x: number, y: number) =>
      Array.from(
        canvas.getContext("2d")!.getImageData(
          Math.floor((centerX + (x - 10) * scale) * dpr),
          Math.floor((centerY + (5 - y) * scale) * dpr),
          1,
          1,
        ).data,
      ).slice(0, 3);
    return {
      padding: pixel(-2, 6.7),
      fence: pixel(0, 6.7),
      drone: pixel(-2, 5.2),
    };
  });
  expect(pixels.padding).toEqual([232, 207, 180]);
  expect(pixels.fence).toEqual([137, 86, 50]);
  expect(pixels.drone).toEqual([38, 132, 222]);
  await expect
    .poll(() => completed, { timeout: 10000 })
    .toBeGreaterThanOrEqual(2);
  expect(maxPending).toBe(1);
  expect(maxSearchPending).toBe(1);
  expect(errors).toEqual([]);
});
