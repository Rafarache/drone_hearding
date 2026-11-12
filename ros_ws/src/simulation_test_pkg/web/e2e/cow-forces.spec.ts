import { test, expect } from "@playwright/test";

const labels = {
  drone_force: "Drone push strength",
  attraction_force: "Cow attraction strength",
  separation_force: "Cow separation strength",
  following_gain: "Cow following strength",
  social_cap: "Cow attraction / following cap",
};
const initialForces = {
  drone_force: 2.7,
  attraction_force: 0.18,
  separation_force: 0.55,
  following_gain: 0.22,
  social_cap: 0.26,
};

test("force controls use installed defaults and survive saving and editing", async ({
  page,
  request,
}) => {
  const defaults = await (await request.get("/api/defaults")).json();
  await page.route("**/api/defaults", (route) =>
    route.fulfill({
      json: {
        ...defaults,
        cow_behavior: "local_interactions",
        cow_forces: initialForces,
      },
    }),
  );
  let saved: any;
  await page.route("**/api/scenarios", (route) => {
    if (route.request().method() === "POST") {
      saved = { ...route.request().postDataJSON(), id: "a".repeat(32) };
      return route.fulfill({ json: saved });
    }
    return route.fulfill({ json: saved ? [saved] : [] });
  });
  await page.goto("/");
  await page.getByRole("button", { name: "New scenario", exact: true }).click();
  const dialog = page.getByRole("dialog");
  for (const key of Object.keys(labels) as (keyof typeof labels)[]) {
    await expect(dialog.getByLabel(labels[key], { exact: true })).toHaveValue(
      String(initialForces[key]),
    );
  }
  const configured = {
    drone_force: 5,
    attraction_force: 0.15,
    separation_force: 0.8,
    following_gain: 0,
    social_cap: 0.2,
  };
  await dialog.getByLabel("Scenario name").fill("Configurable cow forces");
  for (const key of Object.keys(labels) as (keyof typeof labels)[]) {
    await dialog
      .getByLabel(labels[key], { exact: true })
      .fill(String(configured[key]));
  }
  await dialog
    .getByRole("button", { name: "Save scenario", exact: true })
    .click();
  await expect(dialog).not.toBeVisible();
  expect(saved.cow_forces).toEqual(configured);
  await page
    .getByRole("navigation")
    .getByRole("button", { name: /Scenarios/ })
    .click();
  await page
    .locator(".scenario-card")
    .filter({ hasText: saved.name })
    .getByRole("button", { name: /Edit/ })
    .click();
  for (const key of Object.keys(labels) as (keyof typeof labels)[]) {
    await expect(dialog.getByLabel(labels[key], { exact: true })).toHaveValue(
      String(configured[key]),
    );
  }
  await dialog.getByLabel("Cow movement behavior").selectOption("original");
  await expect(
    dialog.getByLabel(labels.drone_force, { exact: true }),
  ).toHaveCount(0);
  await dialog
    .getByLabel("Cow movement behavior")
    .selectOption("local_interactions");
  await expect(
    dialog.getByLabel(labels.drone_force, { exact: true }),
  ).toHaveValue("5");
  await dialog.getByRole("button", { name: "Cancel", exact: true }).click();
});

test("old saved scenarios receive current force defaults when edited", async ({
  page,
  request,
}) => {
  const defaults = await (await request.get("/api/defaults")).json();
  await page.route("**/api/defaults", (route) =>
    route.fulfill({
      json: { ...defaults, cow_forces: initialForces },
    }),
  );
  await page.route("**/api/scenarios", (route) =>
    route.fulfill({
      json: [
        {
          ...defaults,
          id: "b".repeat(32),
          name: "Legacy force settings",
          cow_behavior: "local_interactions",
          cow_forces: null,
        },
      ],
    }),
  );
  await page.goto("/");
  await expect(
    page.getByRole("button", { name: "New scenario", exact: true }),
  ).toBeEnabled();
  await page
    .getByRole("navigation")
    .getByRole("button", { name: /Scenarios/ })
    .click();
  await page
    .locator(".scenario-card")
    .filter({ hasText: "Legacy force settings" })
    .getByRole("button", { name: /Edit/ })
    .click();
  const dialog = page.getByRole("dialog");
  await expect(
    dialog.getByLabel(labels.drone_force, { exact: true }),
  ).toHaveValue("2.7");
  await expect(
    dialog.getByLabel(labels.separation_force, { exact: true }),
  ).toHaveValue("0.55");
  await dialog.getByRole("button", { name: "Cancel", exact: true }).click();
});
