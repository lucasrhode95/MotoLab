export type Location = { project?: string; run?: string; map: boolean; draft: boolean; url: string };
export const readLocation = (): Location => readLocationOf(window.location.pathname + window.location.search);
export function readLocationOf(url: string): Location {
  const { pathname, search } = new URL(url, window.location.origin);
  const parts = pathname.match(/^\/projects\/([a-f0-9]{32})(?:\/runs\/([a-f0-9]{32})|\/(map))?\/?$/);
  const map = parts?.[3] === "map";
  // The map page edits the draft, so it never jumps to the latest run.
  return { project: parts?.[1], run: parts?.[2], map, draft: map || new URLSearchParams(search).get("view") === "draft", url: pathname + search };
}
export type Navigate = (url: string, replace?: boolean) => boolean;
/** What would be lost by leaving. The page asks before it lets go of any of it. */
export type Unsaved = { draft: boolean; draftRejected: boolean; vehicle: boolean; map: boolean };
export const nothingUnsaved = (): Unsaved => ({ draft: false, draftRejected: false, vehicle: false, map: false });
