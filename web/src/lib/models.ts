// Object-detection models: PhotonVision file-name conventions, labels files, the edit form and its patch.
// See docs/OBJECT_DETECTION.md ("Models: the same files PhotonVision takes").
import type { ModelPatch } from '../api/client';
import type { Model, ModelClass, ModelVersion } from '../api/types';

export const MODEL_VERSIONS: { value: ModelVersion; label: string }[] = [
  { value: 'yolov5', label: 'YOLOv5' },
  { value: 'yolov8', label: 'YOLOv8' },
  { value: 'yolo11', label: 'YOLO11' },
];

export function versionLabel(v: string | null | undefined): string {
  if (!v) return '—';
  return MODEL_VERSIONS.find((m) => m.value === v)?.label ?? v;
}

/** The output layout the daemon found in the model. "yolov8" also covers YOLO11. */
export function layoutLabel(l: string | null | undefined): string {
  if (!l) return '—';
  return l === 'yolov5' ? 'YOLOv5' : l === 'yolov8' ? 'YOLOv8 / YOLO11' : l;
}

export type NameConvention = 'photon2025' | 'photonExport';

export const CONVENTION_LABEL: Record<NameConvention, string> = {
  photon2025: 'PhotonVision 2025 naming',
  photonExport: 'a PhotonVision export name',
};

export type ParsedModelName = {
  /** The file name without `.rknn` and without the convention's size / version / label parts. */
  name: string;
  version: ModelVersion | null;
  /** 0 = not in the file name. */
  width: number;
  height: number;
  /** null = the file name carries no labels. */
  labels: string[] | null;
  convention: NameConvention | null;
};

function versionOf(token: string): ModelVersion | null {
  const t = token.toLowerCase();
  if (/^yolov?11/.test(t)) return 'yolo11';
  if (t.startsWith('yolov8')) return 'yolov8';
  if (t.startsWith('yolov5')) return 'yolov5';
  return null;
}

/**
 * The two file names PhotonVision uses on the Orange Pi 5:
 *   `name-640-640-yolov8n.rknn`                    (2025 convention; labels come in `name-640-640-yolov8n-labels.txt`)
 *   `name-RKNN-YOLOV8-640x640-label1_label2.rknn`  (what PhotonVision's "export model" button writes)
 * Any other name gives only `name`: the upload form then asks for the version.
 */
export function parseModelFileName(fileName: string): ParsedModelName {
  const base = fileName.replace(/^.*[\\/]/, '');
  const stem = base.replace(/\.rknn$/i, '');
  const none: ParsedModelName = { name: stem, version: null, width: 0, height: 0, labels: null, convention: null };
  if (!/\.rknn$/i.test(base)) return none;
  const exp = /^(.+)-RKNN-(YOLOV?\d+)-(\d+)x(\d+)-(.+)$/i.exec(stem);
  if (exp) {
    const version = versionOf(exp[2]!);
    const labels = exp[5]!.split('_').filter((l) => l !== '');
    if (version && labels.length > 0) return { name: exp[1]!, version, width: Number(exp[3]), height: Number(exp[4]), labels, convention: 'photonExport' };
  }
  const pv = /^(.+)-(\d+)-(\d+)-(yolov?\d+[a-z]*)$/i.exec(stem);
  if (pv) {
    const version = versionOf(pv[4]!);
    if (version) return { name: pv[1]!, version, width: Number(pv[2]), height: Number(pv[3]), labels: null, convention: 'photon2025' };
  }
  return none;
}

/** A labels file: one label per line (PhotonVision's `-labels.txt`). Blank lines are dropped. */
export function parseLabels(text: string): string[] {
  return text
    .replace(/^\uFEFF/, '')
    .split(/\r?\n/)
    .map((l) => l.trim())
    .filter((l) => l !== '');
}

/** `name-640-640-yolov8n-labels.txt` belongs to `name-640-640-yolov8n.rknn`. */
export function labelsFileFor(modelFile: string): string {
  return modelFile.replace(/\.rknn$/i, '') + '-labels.txt';
}

export type PickedFiles = { model: File | null; labels: File | null; problem?: string };

/** Sorts a file-picker selection into the model and its labels file, and says what is wrong with it. */
export function sortPickedFiles(files: File[]): PickedFiles {
  const models = files.filter((f) => /\.rknn$/i.test(f.name));
  const texts = files.filter((f) => /\.txt$/i.test(f.name));
  const other = files.filter((f) => !/\.(rknn|txt)$/i.test(f.name));
  const model = models[0] ?? null;
  const labels = (model && texts.find((f) => f.name.toLowerCase() === labelsFileFor(model.name).toLowerCase())) ?? texts[0] ?? null;
  let problem: string | undefined;
  if (models.length > 1) problem = 'Pick one .rknn file at a time.';
  else if (other.length > 0) problem = `${other[0]!.name} is not a .rknn model or a labels .txt file.`;
  else if (!model && files.length > 0) problem = 'Pick the .rknn model file. A labels .txt file can be picked together with it.';
  return { model: problem && models.length !== 1 ? null : model, labels, problem };
}

/** The daemon's limit for one model file (docs/API.md POST /models). */
export const MAX_MODEL_BYTES = 64 * 1024 * 1024;

/** Labels as typed, one per line. Commas separate the labels in the upload request, so a label cannot contain one. */
export function labelsFromText(text: string): string[] {
  return text
    .split(/\r?\n/)
    .map((l) => l.trim())
    .filter((l) => l !== '');
}

export function labelsProblem(labels: string[]): string | undefined {
  const bad = labels.find((l) => l.includes(','));
  if (bad) return `“${bad}” contains a comma. Put each label on its own line.`;
  const long = labels.find((l) => l.length > 64);
  if (long) return 'A label can be at most 64 characters.';
  return undefined;
}

// ---------- the edit form ----------

export const SIZE_RANGE = { min: 0, max: 10 } as const;

export type SizeKey = keyof ModelClass;
export const SIZE_FIELDS: { key: SizeKey; label: string; short: string }[] = [
  { key: 'widthM', label: 'Width (m)', short: 'Width' },
  { key: 'heightM', label: 'Height (m)', short: 'Height' },
  { key: 'centerHeightM', label: 'Centre height (m)', short: 'Centre height' },
];

/** Sizes as typed: an empty field means "not set". */
export type ClassForm = Record<SizeKey, string>;
export type ModelForm = { name: string; version: ModelVersion; labels: string; classes: ClassForm[] };

const sizeText = (v: number | null | undefined): string => (v == null ? '' : String(v));
const EMPTY_CLASS: ClassForm = { widthM: '', heightM: '', centerHeightM: '' };

export function toModelForm(m: Model): ModelForm {
  return {
    name: m.name,
    version: m.version,
    labels: m.labels.join('\n'),
    classes: m.labels.map((_, i) => ({ widthM: sizeText(m.classes[i]?.widthM), heightM: sizeText(m.classes[i]?.heightM), centerHeightM: sizeText(m.classes[i]?.centerHeightM) })),
  };
}

/** Sizes belong to class ids (line numbers): when labels are added or removed, the rows follow by position. */
export function withLabels(f: ModelForm, labelsText: string): ModelForm {
  const n = labelsFromText(labelsText).length;
  const classes = Array.from({ length: n }, (_, i) => f.classes[i] ?? { ...EMPTY_CLASS });
  return { ...f, labels: labelsText, classes };
}

/** A size as typed ("0.36", "0,36"); empty = not set. No React here: the mock daemon shares this file. */
export function sizeValue(text: string): { n: number | null; error?: string } {
  const t = text.trim().replace(',', '.');
  if (t === '') return { n: null };
  const n = /^(\d+\.?\d*|\.\d+)$/.test(t) ? Number(t) : NaN;
  if (!Number.isFinite(n) || n < SIZE_RANGE.min || n > SIZE_RANGE.max) return { n: null, error: `Enter a size from ${SIZE_RANGE.min} to ${SIZE_RANGE.max} m, or leave empty` };
  return { n };
}

export type ModelFormErrors = { name?: string; labels?: string; sizes: Record<string, string> };

export function validateModelForm(f: ModelForm): ModelFormErrors {
  const e: ModelFormErrors = { sizes: {} };
  if (f.name.trim() === '') e.name = 'Enter a name';
  else if (f.name.length > 64) e.name = 'Use at most 64 characters';
  e.labels = labelsProblem(labelsFromText(f.labels)); // no labels is allowed: objects are then named by class number
  f.classes.forEach((c, i) => {
    for (const { key } of SIZE_FIELDS) {
      const r = sizeValue(c[key]);
      if (r.error) e.sizes[`${i}.${key}`] = r.error;
    }
  });
  return e;
}

export function hasErrors(e: ModelFormErrors): boolean {
  return !!e.name || !!e.labels || Object.keys(e.sizes).length > 0;
}

function classesOf(f: ModelForm): ModelClass[] {
  return f.classes.map((c) => ({ widthM: sizeValue(c.widthM).n, heightM: sizeValue(c.heightM).n, centerHeightM: sizeValue(c.centerHeightM).n }));
}

/** The partial body for `PUT /models/{id}`: only what differs from the saved model. */
export function modelPatch(f: ModelForm, base: Model): ModelPatch {
  const out: ModelPatch = {};
  if (f.name.trim() !== base.name) out.name = f.name.trim();
  if (f.version !== base.version) out.version = f.version;
  const labels = labelsFromText(f.labels);
  if (labels.length !== base.labels.length || labels.some((l, i) => l !== base.labels[i])) out.labels = labels;
  const classes = classesOf(f);
  const same = classes.length === base.labels.length && classes.every((c, i) => SIZE_FIELDS.every(({ key }) => (c[key] ?? null) === (base.classes[i]?.[key] ?? null)));
  if (!same) out.classes = classes;
  return out;
}

/** "front, rear" from camera ids, using the nicknames the dashboard knows. */
export function cameraNames(ids: string[], nick: (id: string) => string | undefined): string {
  return ids.map((id) => nick(id) || id).join(', ');
}

export function plural(n: number, one: string, many = `${one}s`): string {
  return `${n} ${n === 1 ? one : many}`;
}
