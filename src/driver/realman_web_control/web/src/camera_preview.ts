export function startCameraPreviews() {
  document.querySelectorAll<HTMLElement>("[data-camera]").forEach((card) => {
    const image = card.querySelector<HTMLImageElement>("img")!;
    const status = card.querySelector<HTMLElement>("[data-camera-status]")!;
    const placeholder = card.querySelector<HTMLElement>("[data-camera-placeholder]")!;
    let url = "";
    let stopped = false;
    window.addEventListener("pagehide", () => { stopped = true; if (url) URL.revokeObjectURL(url); });
    async function refresh() {
      if (stopped) return;
      if (!document.hidden) {
        try {
          const response = await fetch(`/api/cameras/${card.dataset.camera}.jpg`,
            { cache: "no-store", signal: AbortSignal.timeout(1500) });
          if (!response.ok) throw new Error("相机暂不可用");
          const next = URL.createObjectURL(await response.blob());
          image.src = next;
          if (url) URL.revokeObjectURL(url);
          url = next;
          image.hidden = false;
          placeholder.hidden = true;
          status.textContent = "实时 · 5 FPS";
          status.classList.add("active");
        } catch {
          image.hidden = true;
          image.removeAttribute("src");
          if (url) { URL.revokeObjectURL(url); url = ""; }
          placeholder.hidden = false;
          placeholder.textContent = "相机未连接或画面已过期";
          status.textContent = "无新画面";
          status.classList.remove("active");
        }
      }
      window.setTimeout(refresh, 200);
    }
    void refresh();
  });
}
