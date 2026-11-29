import { expect, test, type Route } from "@playwright/test";

test("episode tags keep typed values, defaults and unsaved edits across sidebar refresh", async ({ page }) => {
  let defaults = { success: true, arm: null as string | null, lighting_level: null as number | null };
  let failNextEpisodeSave = false;
  let episode: { tags: Record<string, unknown>; tag_sources: Record<string, string>; revision: number; complete: boolean } = { tags: { success: true, arm: null as string | null, date: "2026-10-22", lighting_level: null as number | null },
    tag_sources: { success: "default", arm: "default", date: "derived", lighting_level: "default" }, revision: 0, complete: false };
  const fulfill = (route: Route, body: object) => route.fulfill({ contentType: "application/json", body: JSON.stringify(body) });
  await page.route("**/api/lerobot", (route) => fulfill(route, { sessions: [{ session_id: "episode-1", episode_index: 0,
    frames: 10, fps: 10, task: "pick", ...episode }] }));
  await page.route("**/api/lerobot/pending", (route) => fulfill(route, { sessions: [] }));
  await page.route("**/api/lerobot/trash", (route) => fulfill(route, { sessions: [] }));
  await page.route("**/api/recording/tag-defaults", async (route) => {
    if (route.request().method() === "PUT") defaults = JSON.parse(route.request().postData() ?? "{}").tags;
    await fulfill(route, { tags: defaults, meta_synced: true });
  });
  await page.route("**/api/recording/episode-1/tags", async (route) => {
    if (route.request().method() === "PUT") {
      if (failNextEpisodeSave) {
        failNextEpisodeSave = false;
        await route.fulfill({ status: 409, body: "revision conflict" });
        return;
      }
      const body = JSON.parse(route.request().postData() ?? "{}");
      expect(body.revision).toBe(episode.revision);
      episode = { ...episode, tags: { ...episode.tags, ...body.set }, revision: episode.revision + 1,
        tag_sources: { ...episode.tag_sources, ...Object.fromEntries(Object.keys(body.set).map((key) => [key, "manual"])) } };
      for (const key of body.reset ?? []) {
        episode.tags[key] = key === "success" ? true : null;
        episode.tag_sources[key] = "default";
      }
    }
    await fulfill(route, { ...episode, session_id: "episode-1", meta_synced: true });
  });
  await page.goto("/");
  await page.getByRole("button", { name: "转换" }).click();
  await page.locator("#tag-defaults-button").click();
  await expect(page.locator("#tags-dialog")).toBeVisible();
  await page.locator("#tags-fields .tag-row").first().locator("select").selectOption("false");
  await page.locator("#tags-save").click();
  await page.locator("#tags-close").click();
  await page.locator("#tag-defaults-button").click();
  await expect(page.locator("#tags-fields .tag-row").first().locator("select")).toHaveValue("false");
  await page.locator("#tags-close").click();
  await page.locator('.episode-item[data-session="episode-1"] [data-action="tags"]').click();
  await page.locator("#tags-fields .tag-row").first().locator("select").selectOption("false");
  await page.locator("#tags-add").click();
  const custom = page.locator("#tags-fields .tag-row").last();
  await custom.locator(".tag-key").fill("object_count");
  await custom.locator(".tag-type").selectOption("int");
  await custom.locator(".tag-value").fill("2");
  await page.waitForTimeout(5200);
  await expect(custom.locator(".tag-key")).toHaveValue("object_count");
  await page.locator("#tags-save").click();
  await expect(page.locator("#tags-message")).toContainText("已保存");
  await page.locator("#tags-close").click();
  await page.locator("#tag-filter-key").selectOption("success");
  await page.locator("#tag-filter-value").fill("false");
  await expect(page.locator('#replay-episodes .episode-item[data-session="episode-1"]')).toBeVisible();
  await page.locator('.episode-item[data-session="episode-1"] [data-action="tags"]').click();
  await expect(page.locator("#tags-fields .tag-row").first().locator("small")).toHaveText("人工");
  await expect(page.locator("#tags-fields .tag-row").last().locator(".tag-type")).toHaveValue("int");
  await page.locator("#tags-fields .tag-row").first().locator(".tag-reset-check").check();
  await page.locator("#tags-save").click();
  await expect(page.locator("#tags-fields .tag-row").first().locator("small")).toHaveText("默认");
  await page.locator("#tags-fields .tag-row").first().locator("select").selectOption("false");
  failNextEpisodeSave = true;
  await page.locator("#tags-save").click();
  await expect(page.locator("#tags-message.error")).toContainText("revision conflict");
  await page.locator("#tags-save").click();
  await expect(page.locator("#tags-message")).toContainText("已保存");
});

test("live workspace presents FK position and direct driver velocity in 2D and 3D", async ({ page }) => {
  test.setTimeout(30_000);
  await page.routeWebSocket("/ws", (socket) => {
    const velocity = (commandedLinear: number[], commandedAngular: number[], measuredLinear: number[], measuredAngular: number[]) => ({
      measured_frame_id: "l/base_link",
      measured_valid: true,
      measured_age_ms: 12,
      commanded_linear_velocity_mps: commandedLinear,
      commanded_angular_velocity_radps: commandedAngular,
      measured_linear_velocity_mps: measuredLinear,
      measured_angular_velocity_radps: measuredAngular,
    });
    const snapshot = (joint1: number) => JSON.stringify({
      type: "recording_snapshot",
      recording: { state: 0, detail: "实时观测", elapsed_sec: 0, remaining_sec: 0, dropped_samples: 0 },
      arms: {
        l: { connected: true, positions_rad: [joint1, 0, 0, 0, 0, 0], cartesian_velocity: velocity([0.3, 0, 0], [0, 0, 0.7], [0.2, 0, 0], [0, 0, 0.5]) },
        m: { connected: true, positions_rad: [0, 0, 0, 0, 0, 0], cartesian_velocity: { ...velocity([0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0]), measured_frame_id: "m/base_link" } },
        r: { connected: true, positions_rad: [0, 0, 0, 0, 0, 0], cartesian_velocity: { ...velocity([0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0]), measured_frame_id: "r/base_link" } },
      },
      grippers: {},
      preview_cameras: {},
    });
    socket.send(JSON.stringify({ type: "hello", read_only_robot: true }));
    setTimeout(() => socket.send(snapshot(0)), 400);
  });

  await page.goto("/");

  await expect(page.locator("#motion-l")).toContainText("位置", { timeout: 15_000 });
  await expect(page.locator("#motion-l")).toContainText(/驱动线速度\s+0\.200/, { timeout: 15_000 });
  await expect(page.locator("#motion-l")).toContainText(/驱动角速度\s+0\.500/, { timeout: 15_000 });
  await expect(page.locator("#motion-l")).toContainText(/控制线速度\s+0\.300/, { timeout: 15_000 });
  await expect(page.locator("#motion-l")).toContainText(/控制角速度\s+0\.700/, { timeout: 15_000 });
  await expect(page.locator("#motion-l svg")).toHaveCount(2, { timeout: 15_000 });
  await expect(page.locator("#motion-l")).toContainText("驱动测量 · 12 ms", { timeout: 15_000 });
  await expect(page.locator("#motion-viewer")).toHaveAttribute("data-velocity-vectors", "actual+commanded");
  await expect(page.locator("#motion-viewer")).toHaveAttribute("data-end-effector-markers", "active");
});

test("replay workspace synchronizes camera tiles and exposes added canonical features", async ({ page }) => {
  await page.route("**/api/lerobot", (route) =>
    route.fulfill({
      contentType: "application/json",
      body: JSON.stringify({
        sessions: [
          {
            session_id: "episode-1",
            repo_id: "realman/test",
            episode_index: 0,
            frames: 1,
            fps: 10,
            task: "pick the object",
            quality: { invalid_frames: 0 },
          },
        ],
      }),
    }),
  );
  await page.route("**/api/lerobot/pending", (route) =>
    route.fulfill({ contentType: "application/json", body: JSON.stringify({ sessions: [] }) }),
  );
  await page.route("**/api/lerobot/trash", (route) =>
    route.fulfill({ contentType: "application/json", body: JSON.stringify({ sessions: [] }) }),
  );
  await page.route("**/api/lerobot/episode-1/summary", (route) =>
    route.fulfill({
      contentType: "application/json",
      body: JSON.stringify({
        features: {
          "observation.joint_position": {
            dtype: "float32",
            shape: [18],
            names: Array.from({ length: 18 }, (_, index) => `${["l", "m", "r"][Math.floor(index / 6)]}.joint_${(index % 6) + 1}`),
          },
          "action.command.gripper": { dtype: "float32", shape: [3], names: ["gripper_left", "gripper_mid", "gripper_right"] },
          "observation.user_added_scalar": { dtype: "float32", shape: [] },
          "quality.sync_error_ns": { dtype: "int64", shape: [2], names: ["image:front", "/l/joint_states"] },
          "quality.valid": { dtype: "bool", shape: [1], names: ["valid"] },
          "observation.images.front": { dtype: "video", shape: [] },
          "observation.images.wrist": { dtype: "video", shape: [] },
        },
        quality: { invalid_frames: 0 },
        canonical: {
          joint_names: ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"],
          base_frames: ["l/base_link", "m/base_link", "r/base_link"],
          units: { position: "rad" },
          quality_sync_source_ids: ["image:front", "/l/joint_states"],
        },
      }),
    }),
  );
  await page.route("**/api/lerobot/episode-1/frames", (route) =>
    route.fulfill({
      contentType: "application/json",
      body: JSON.stringify({
        frames: [
            {
              frame_index: 0,
              timestamp_ns: 1_000_000_000,
              state: Array(21).fill(0),
              action: [],
              features: {
                "observation.joint_position": [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17],
                "action.command.gripper": [0, 0.5, 1],
                "observation.user_added_scalar": 2.5,
                "quality.sync_error_ns": [1, -1],
                "quality.valid": [true],
              },
              source_timestamps_ns: { "image:front": "1000000001", "/l/joint_states": "999999999" },
              cameras: { front: true, wrist: true },
            },
            {
              frame_index: 1,
              timestamp_ns: 1_100_000_000,
              state: Array(21).fill(0),
              action: [],
              features: {
                "observation.joint_position": [10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 0],
                "action.command.gripper": [0.1, 0.6, 0.9],
                "observation.user_added_scalar": 3.5,
                "quality.sync_error_ns": [2, 3],
                "quality.valid": [false],
              },
              source_timestamps_ns: { "image:front": "1100000002", "/l/joint_states": "1100000003" },
              cameras: { front: true, wrist: true },
            },
        ],
      }),
    }),
  );
  await page.route("**/api/lerobot/episode-1/video/*", (route) =>
    route.fulfill({ status: 200, contentType: "video/mp4", body: "" }),
  );

  await page.goto("/");
  await expect(page.locator("html")).toHaveCSS("--blue", "#55a6ff");
  await page.getByRole("button", { name: "转换" }).click();
  await expect(page.locator("#replay-search")).toBeVisible();
  await expect(page.locator('#replay-filter option[value="pick the object"]')).toHaveCount(1);
  await expect(page.locator('.episode-item[data-session="episode-1"] [data-action="hide"]')).toHaveText("隐藏");
  await page.locator('.episode-item[data-session="episode-1"] .episode-main').click();

  await expect(page.locator("#replay-cameras .camera-card")).toHaveCount(2);
  await expect(page.locator('#replay-cameras .camera-card[data-camera="front"] video')).toHaveAttribute("src", /\/api\/lerobot\/episode-1\/video\/front$/);
  await expect(page.locator('#replay-feature-select option[value="action.command.gripper"]')).toHaveCount(1);
  await expect(page.locator('#replay-feature-select option[value="observation.user_added_scalar"]')).toHaveCount(1);
  await page.locator("#replay-feature-select").selectOption("observation.joint_position");
  const rawFrame = page.locator("#replay-feature-raw");
  await expect.poll(async () => JSON.parse((await rawFrame.textContent()) ?? "{}").dimensions?.length).toBe(18);
  await expect(page.locator("#replay-joint-filter input[data-dim]")).toHaveCount(18);
  await expect.poll(async () => JSON.parse((await rawFrame.textContent()) ?? "{}").value?.[17]).toBe(17);
  await page.locator("#replay-feature-select").selectOption("quality.sync_error_ns");
  await expect.poll(async () => JSON.parse((await rawFrame.textContent()) ?? "{}").dimensions)
    .toEqual(["image:front", "/l/joint_states"]);
  await expect.poll(async () => JSON.parse((await rawFrame.textContent()) ?? "{}").value).toEqual([1, -1]);
  await page.locator("#replay-feature-select").selectOption("quality.valid");
  await expect.poll(async () => JSON.parse((await rawFrame.textContent()) ?? "{}").dimensions).toEqual(["valid"]);
  await expect.poll(async () => JSON.parse((await rawFrame.textContent()) ?? "{}").value).toEqual([true]);
  await expect(page.locator("#replay-feature-chart canvas").first()).toBeVisible();
  const pageWidth = await page.evaluate(() => ({
    document: document.documentElement.scrollWidth,
    viewport: window.innerWidth,
  }));
  expect(pageWidth.document).toBeLessThanOrEqual(pageWidth.viewport + 1);

  await page.getByRole("button", { name: "录制" }).click();
  await expect(page.locator("#tab-record")).toBeVisible();
});
