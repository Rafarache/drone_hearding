import { expect, test } from "@playwright/test";

test("compares archived builds and keeps the batch queue compact", async ({
  page,
  request,
}) => {
  const scenario = await (await request.get("/api/defaults")).json();
  const runs = ["a", "b"].map((letter, index) => ({
    id: letter.repeat(32),
    scenario_id: "pasture",
    scenario: { ...scenario, name: "Pasture comparison" },
    batch_id: "c".repeat(32),
    batch_name: "Comparison fixtures",
    status: index ? "timed_out" : "success",
    created_at: "2026-11-01T00:00:00Z",
    repetition: index + 1,
    simulation_duration_s: 30 + index * 10,
    entities: [
      { name: "cow0", kind: "cow", index: 0 },
      { name: "/drone0", kind: "drone", index: 0 },
    ],
  }));
  await page.route("**/api/runs", (route) => route.fulfill({ json: runs }));
  await page.route("**/api/runs/*/statistics", (route) =>
    route.fulfill({
      json: {
        elapsed_s: 30,
        real_duration_s: 40,
        cow_distance_m: 10,
        drone_distance_m: 12,
        cows_at_goal: 1,
        cows_expected: 1,
        missing_entities: [],
        entities: runs[0].entities.map((entity) => ({
          ...entity,
          final_goal_distance_m: 2,
          closest_fence_distance_m: 0,
          series: [
            [0, 0, 0, 10, 3, false],
            [5, 8, 1, 2, -1, false],
          ],
        })),
      },
    }),
  );
  await page.route("**/api/statistics/builds", (route) =>
    route.fulfill({
      json: Object.fromEntries(
        runs.map((run, index) => [
          run.id,
          {
            id: `build-${index}`,
            revision: "0123456789",
            fingerprint: `dirty-${index}`,
            identified: true,
          },
        ]),
      ),
    }),
  );
  await page.route("**/api/batches", (route) =>
    route.fulfill({
      json: [
        {
          id: runs[0].batch_id,
          name: runs[0].batch_name,
          status: "finished",
          created: runs[0].created_at,
          runs,
        },
      ],
    }),
  );
  await page.goto("/");
  await page.getByRole("button", { name: "Statistics", exact: true }).click();
  await expect(page).toHaveURL(/#statistics$/);
  await expect(page.getByRole("combobox", { name: "Scenario" })).toHaveValue(
    "pasture",
  );
  await expect(page.getByText("Compare runs · 2/8")).toBeVisible();
  await page
    .getByRole("combobox", { name: "Compare", exact: true })
    .selectOption("drone:0");
  await page.getByRole("combobox", { name: "Entity metric" }).selectOption("4");
  await expect(
    page.getByRole("img", {
      name: "Signed distance to fence in m by simulation time",
    }),
  ).toBeVisible();
  await page.getByRole("button", { name: "Table", exact: true }).click();
  await expect(
    page.getByRole("columnheader", { name: "Closest to fence (m)" }),
  ).toBeVisible();
  await page
    .getByRole("combobox", { name: "Compare", exact: true })
    .selectOption("run");
  await expect(
    page.getByRole("heading", { name: "Build averages for selected runs" }),
  ).toBeVisible();
  await expect(
    page.getByRole("cell", { name: "01234567 · dirty-0" }).first(),
  ).toBeVisible();
  await expect(
    page.getByRole("cell", { name: "01234567 · dirty-1" }).first(),
  ).toBeVisible();

  await page.getByRole("button", { name: /Batch queue/ }).click();
  const row = page.getByRole("button", {
    name: /Repeat 1.*Pasture comparison|Pasture comparison.*Repeat 1/,
  });
  await expect(row).toBeVisible();
  expect((await row.boundingBox())!.height).toBeLessThanOrEqual(36);
});
