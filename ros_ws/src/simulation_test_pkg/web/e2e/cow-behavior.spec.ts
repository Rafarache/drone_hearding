import { test, expect } from "@playwright/test";

test("cow behavior selection defaults, saves, and survives editing", async ({
  page,
  request,
}) => {
  const name = `Cow behavior check ${Date.now()}`;
  // Isolate the test from the running backend's installed defaults.
  const defaults = await (await request.get("/api/defaults")).json();
  await page.route("**/api/defaults", (route) =>
    route.fulfill({
      json: { ...defaults, cow_behavior: "local_interactions" },
    }),
  );
  let saved: any;
  await page.route("**/api/scenarios", async (route) => {
    if (route.request().method() === "POST") {
      saved = { ...route.request().postDataJSON(), id: "d".repeat(32) };
      return route.fulfill({ json: saved });
    }
    return route.fulfill({ json: saved ? [saved] : [] });
  });
  await page.goto("/");
  await page.getByRole("button", { name: "New scenario", exact: true }).click();
  const dialog = page.getByRole("dialog");
  const selector = dialog.getByLabel("Cow movement behavior");
  await expect(selector).toBeInViewport();
  await expect(selector).toHaveValue("local_interactions");
  await dialog.getByLabel("Scenario name").fill(name);
  await selector.selectOption("original");
  await dialog
    .getByRole("button", { name: "Save scenario", exact: true })
    .click();
  await expect(dialog).not.toBeVisible();
  expect(saved.cow_behavior).toBe("original");
  await page
    .getByRole("navigation")
    .getByRole("button", { name: /Scenarios/ })
    .click();
  const card = page.locator(".scenario-card").filter({ hasText: name });
  await card.getByRole("button", { name: /Edit/ }).click();
  await expect(selector).toHaveValue("original");
  await selector.selectOption("local_interactions");
  await dialog.getByRole("button", { name: "Cancel", exact: true }).click();
});

for (const viewport of [
  { width: 1280, height: 720 },
  { width: 390, height: 844 },
]) {
  test(`cow behavior selector is visible when modal opens at ${viewport.width}px`, async ({
    page,
  }) => {
    await page.setViewportSize(viewport);
    await page.goto("/");
    await page
      .getByRole("button", { name: "New scenario", exact: true })
      .click();
    const selector = page
      .getByRole("dialog")
      .getByLabel("Cow movement behavior");
    await expect(selector).toBeInViewport();
    await expect(selector.locator("option")).toHaveText([
      "Original",
      "Improved local interactions",
    ]);
  });
}
