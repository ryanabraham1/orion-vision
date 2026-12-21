import { act, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { FakeXMLHttpRequest, setup } from './test/harness';
import { MockDaemon } from '../mock/daemon';
import { resetOverlayModeCache } from './lib/overlayMode';

afterEach(() => {
  vi.unstubAllGlobals();
  resetOverlayModeCache();
});

const FRONT = 'usb-0:1.2';
const REAR = 'usb-0:1.3';
const CAM = `#/cameras/${encodeURIComponent(FRONT)}`;
const OBJ = `${CAM}?tab=objects`;
const MODELS = '#/settings?tab=models';
const GAME = 'gamepieces-RKNN-YOLO11-640x640-algae_coral';
const NOTES = 'notes-640-640-yolov8n';
const calls = (d: MockDaemon, method: string, part: string) => d.calls.filter((c) => c.method === method && c.path.includes(part));
const configPuts = (d: MockDaemon) => calls(d, 'PUT', '/config');
const front = (d: MockDaemon) => d.cams.find((c) => c.id === FRONT)!;
const card = (title: string) => screen.getByRole('heading', { name: title }).closest('section')!;
const save = () => screen.getByRole('button', { name: 'Save changes' });

/** A file that passes the mock daemon's "is this an RKNN model" check. */
const rknn = (name: string, body = 'RKNN\0\0\0\0model') => new File([body], name, { type: 'application/octet-stream' });
const labelsFile = (name: string, text: string) => new File([text], name, { type: 'text/plain' });
const picker = () => screen.getByLabelText('Model file and labels file to upload') as HTMLInputElement;

describe('camera page: object detection settings', () => {
  it('edits go through the unsaved-changes bar and save only what changed', async () => {
    const { daemon, user } = await setup({ hash: OBJ });
    const conf = await screen.findByLabelText('Confidence');
    expect(conf).toHaveValue('0.5');
    expect(screen.getByRole('switch', { name: 'Detect objects' })).toBeChecked();
    expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument();
    await user.clear(conf);
    await user.type(conf, '0.6');
    expect(screen.getByText('You have unsaved changes.')).toBeInTheDocument();
    expect(configPuts(daemon)).toHaveLength(0); // nothing is sent until Save
    await user.click(save());
    await waitFor(() => expect(configPuts(daemon)).toHaveLength(1));
    expect(configPuts(daemon)[0]!.body).toEqual({ objectDetection: { confidence: 0.6 } });
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    expect(front(daemon).config.objectDetection!.confidence).toBe(0.6);
  });

  it('the slider and the number show the same value', async () => {
    const { daemon, user } = await setup({ hash: OBJ });
    const slider = await screen.findByRole('slider', { name: 'NMS overlap, slider' });
    expect(slider).toHaveValue('0.45');
    expect(slider).toHaveAttribute('min', '0');
    expect(slider).toHaveAttribute('max', '1');
    fireEvent.change(slider, { target: { value: '0.3' } });
    expect(screen.getByLabelText('NMS overlap')).toHaveValue('0.3');
    const conf = screen.getByLabelText('Confidence');
    await user.clear(conf);
    await user.type(conf, '0.25');
    expect(screen.getByRole('slider', { name: 'Confidence, slider' })).toHaveValue('0.25');
    await user.click(save());
    await waitFor(() => expect(configPuts(daemon)).toHaveLength(1));
    expect(configPuts(daemon)[0]!.body).toEqual({ objectDetection: { confidence: 0.25, nms: 0.3 } });
  });

  it('a value outside its range is flagged on the field and on the tab, and cannot be saved', async () => {
    const { daemon, user } = await setup({ hash: OBJ });
    const conf = await screen.findByLabelText('Confidence');
    await user.clear(conf);
    await user.type(conf, '1.5');
    expect(conf).toHaveAttribute('aria-invalid', 'true');
    expect(screen.getByText('At most 1')).toBeInTheDocument();
    expect(screen.getByRole('tab', { name: 'Objects (needs attention)' })).toBeInTheDocument();
    expect(save()).toBeDisabled();
    expect(screen.getByText('Fix the highlighted fields to save.')).toBeInTheDocument();
    await user.clear(conf);
    await user.type(conf, '0'); // below the documented 0.01
    expect(conf).toHaveAttribute('aria-invalid', 'true');
    await user.clear(conf);
    await user.type(conf, '0.4');
    expect(screen.getByRole('tab', { name: 'Objects' })).toBeInTheDocument();
    expect(save()).toBeEnabled();
    // the advanced fields validate the same way
    await user.click(screen.getByRole('button', { name: /Advanced object detection/ }));
    const most = screen.getByLabelText('Most objects per result');
    await user.clear(most);
    await user.type(most, '65');
    expect(save()).toBeDisabled();
    await user.clear(most);
    await user.type(most, '2.5');
    expect(screen.getByText('Enter a whole number')).toBeInTheDocument();
    expect(configPuts(daemon)).toHaveLength(0);
  });

  it('discard puts every field back', async () => {
    const { daemon, user } = await setup({ hash: OBJ });
    await user.click(await screen.findByRole('switch', { name: 'Detect objects' }));
    await user.click(screen.getByRole('checkbox', { name: 'coral' }));
    expect(screen.getByText('You have unsaved changes.')).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Discard' }));
    expect(screen.getByRole('switch', { name: 'Detect objects' })).toBeChecked();
    expect(screen.getByRole('checkbox', { name: 'coral' })).not.toBeChecked();
    expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument();
    expect(configPuts(daemon)).toHaveLength(0);
  });

  it('class filter: ticked labels are sent as class ids, and nothing ticked means every class', async () => {
    const { daemon, user } = await setup({ hash: OBJ });
    const coral = await screen.findByRole('checkbox', { name: 'coral' });
    expect(screen.getByRole('checkbox', { name: 'algae' })).not.toBeChecked();
    expect(screen.getByText('None ticked: every class is detected.')).toBeInTheDocument();
    await user.click(coral);
    expect(screen.getByText('Only the 1 ticked class is detected.')).toBeInTheDocument();
    await user.click(save());
    await waitFor(() => expect(configPuts(daemon)).toHaveLength(1));
    expect(configPuts(daemon)[0]!.body).toEqual({ objectDetection: { classes: [1] } });
    // unticking it again is a change back to "all"
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    await user.click(screen.getByRole('checkbox', { name: 'coral' }));
    await user.click(save());
    await waitFor(() => expect(configPuts(daemon)).toHaveLength(2));
    expect(configPuts(daemon)[1]!.body).toEqual({ objectDetection: { classes: [] } });
  });

  it('choosing another model lists its labels and clears a class filter made for the old one', async () => {
    const { daemon, user } = await setup({
      hash: OBJ,
      before: (d) => {
        d.cams.find((c) => c.id === FRONT)!.config.objectDetection!.classes = [1];
      },
    });
    const model = (await screen.findByLabelText('Model')) as HTMLSelectElement;
    await waitFor(() => expect(within(model).getByRole('option', { name: 'Game pieces 2025' })).toBeInTheDocument());
    expect(model).toHaveValue(GAME);
    expect(screen.getByRole('checkbox', { name: 'coral' })).toBeChecked();
    expect(within(model).getAllByRole('option').map((o) => o.textContent)).toEqual(['None', 'Game pieces 2025', NOTES]);
    await user.selectOptions(model, NOTES);
    expect(screen.getByRole('checkbox', { name: 'note' })).not.toBeChecked();
    expect(screen.queryByRole('checkbox', { name: 'coral' })).not.toBeInTheDocument();
    await user.click(save());
    await waitFor(() => expect(configPuts(daemon)).toHaveLength(1));
    expect(configPuts(daemon)[0]!.body).toEqual({ objectDetection: { model: NOTES, classes: [] } });
  });

  it('rarely used settings sit under Advanced, count their changes and reset to the defaults', async () => {
    const { daemon, user } = await setup({ hash: OBJ });
    const adv = await screen.findByRole('button', { name: 'Advanced object detection' });
    expect(adv).toHaveAttribute('aria-expanded', 'false');
    expect(screen.queryByLabelText('Parallel NPU cores')).not.toBeInTheDocument();
    await user.click(adv);
    expect(screen.getByText('All 5 values at their defaults.')).toBeInTheDocument();
    const cores = screen.getByLabelText('Parallel NPU cores') as HTMLSelectElement;
    expect(within(cores).getAllByRole('option').map((o) => o.textContent)).toEqual(['Auto', '1', '2', '3']);
    await user.selectOptions(cores, '2');
    await user.selectOptions(screen.getByLabelText('3D position'), 'ground');
    await user.selectOptions(screen.getByLabelText('Input colour'), 'gray');
    const rate = screen.getByLabelText('Max rate (fps)');
    await user.clear(rate);
    await user.type(rate, '30');
    expect(screen.getByText('4 of 5 values changed from the default.')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: /Advanced object detection.*4 changed/ })).toBeInTheDocument();
    await user.click(save());
    await waitFor(() => expect(configPuts(daemon)).toHaveLength(1));
    expect(configPuts(daemon)[0]!.body).toEqual({ objectDetection: { parallelism: 2, solve: 'ground', color: 'gray', maxFps: 30 } });
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    await user.click(screen.getByRole('button', { name: 'Reset to defaults' }));
    expect(screen.getByText('All 5 values at their defaults.')).toBeInTheDocument();
    await user.click(save());
    await waitFor(() => expect(configPuts(daemon)).toHaveLength(2));
    expect(configPuts(daemon)[1]!.body).toEqual({ objectDetection: { parallelism: 0, solve: 'auto', color: 'auto', maxFps: 0 } });
  });

  it('shows what the daemon rejected and keeps the edit', async () => {
    const { daemon, user } = await setup({ hash: OBJ });
    await user.click(await screen.findByRole('checkbox', { name: 'algae' }));
    daemon.faults.push({ match: '/config', method: 'PUT', once: true, res: { status: 400, json: { error: { code: 'invalid', message: 'objectDetection.classes: class 0 is not in the model' } } } });
    await user.click(save());
    expect(await screen.findByRole('alert')).toHaveTextContent('Could not save: objectDetection.classes: class 0 is not in the model');
    expect(screen.getByRole('checkbox', { name: 'algae' })).toBeChecked();
    expect(save()).toBeEnabled(); // the edit is still there to save again
  });

  it('with no models it says so and links to the models card in Settings', async () => {
    await setup({
      hash: OBJ,
      before: (d) => {
        d.models = [];
        Object.assign(d.cams.find((c) => c.id === FRONT)!.config.objectDetection!, { model: '', enabled: false });
      },
    });
    expect(await screen.findByText('No models yet')).toBeInTheDocument();
    expect(screen.getByRole('link', { name: 'Upload a model in Settings' })).toHaveAttribute('href', MODELS);
    expect(screen.queryByLabelText('Model')).not.toBeInTheDocument();
  });

  it('a selected model that is no longer on the coprocessor stays visible as missing', async () => {
    await setup({
      hash: OBJ,
      before: (d) => {
        d.cams.find((c) => c.id === FRONT)!.config.objectDetection!.model = 'gone-640-640-yolov8n';
      },
    });
    const model = (await screen.findByLabelText('Model')) as HTMLSelectElement;
    await waitFor(() => expect(within(model).getByRole('option', { name: 'gone-640-640-yolov8n (missing)' })).toBeInTheDocument());
    expect(model).toHaveValue('gone-640-640-yolov8n');
    expect(screen.getByText('This model is no longer on the coprocessor. Select another one.')).toBeInTheDocument();
    // the live readout has the daemon's own error
    expect(within(card('Detector status')).getByText('Error')).toBeInTheDocument();
    expect(within(card('Detector status')).getByRole('alert')).toHaveTextContent('model "gone-640-640-yolov8n" not found');
  });
});

describe('camera page: live readout and object list', () => {
  it('shows the state, the loaded model, workers, rate, timing and counters', async () => {
    const { user, pump } = await setup({ hash: OBJ });
    await pump(1500);
    const st = card('Detector status');
    expect(within(st).getByText('Running')).toBeInTheDocument();
    const row = (k: string) => within(st).getByText(k).parentElement!;
    await waitFor(() => expect(row('Model')).toHaveTextContent('Game pieces 2025'));
    expect(row('Model input')).toHaveTextContent('640 × 640, colour');
    expect(row('Output layout')).toHaveTextContent('YOLOv8 / YOLO11');
    expect(row('Quantized')).toHaveTextContent('Yes (int8)');
    expect(row('Classes in the model')).toHaveTextContent('2');
    expect(row('Workers')).toHaveTextContent('3 on NPU cores 0, 1, 2');
    expect(row('Rate')).toHaveTextContent(/\d+\.\d fps/);
    const times = within(st).getByRole('table', { name: 'Time per result, ms' });
    expect(within(times).getByRole('row', { name: /Inference/ })).toHaveTextContent(/1\d\.\d/);
    expect(within(times).getByRole('row', { name: /Capture to publish/ })).toHaveTextContent('44.9');
    await user.click(within(st).getByRole('button', { name: 'Show counters' }));
    expect(within(st).getByText('Results published')).toBeInTheDocument();
    expect(within(st).getByText('Worker restarts').parentElement).toHaveTextContent('0');
  });

  it('lists the objects of the latest result with position, distance and method', async () => {
    const { pump } = await setup({ hash: OBJ });
    await pump(1500);
    const list = await screen.findByRole('list', { name: 'Objects in view' });
    const items = within(list).getAllByRole('listitem');
    expect(items.length).toBeGreaterThanOrEqual(2);
    const algae = items.find((li) => li.textContent!.includes('algae'))!;
    expect(algae).toHaveTextContent(/\d+%/);
    expect(algae).toHaveTextContent(/track \d+/);
    expect(algae).toHaveTextContent(/yaw −?\d+\.\d°, elevation −?\d+\.\d°/);
    expect(algae).toHaveTextContent(/x −?\d+\.\d\d y −?\d+\.\d\d z −?\d+\.\d\d m/);
    expect(algae).toHaveTextContent(/\d\.\d\d m ± 0\.\d\d/);
    expect(algae).toHaveTextContent('Ground plane + size');
    // most confident first
    const pcts = items.map((li) => Number(/(\d+)%/.exec(li.textContent!)![1]));
    expect([...pcts].sort((a, b) => b - a)).toEqual(pcts);
  });

  it('says so when nothing is in view, and explains an uncalibrated camera', async () => {
    const { pump } = await setup({
      hash: OBJ,
      before: (d) => {
        d.cams.find((c) => c.id === FRONT)!.config.objectDetection!.confidence = 0.99;
      },
    });
    await pump(1500);
    expect(await within(card('Objects in view')).findByText('No objects in view.')).toBeInTheDocument();
    expect(screen.queryByRole('list', { name: 'Objects in view' })).not.toBeInTheDocument();
  });

  it('an uncalibrated camera lists objects without bearings or positions', async () => {
    const { pump } = await setup({
      hash: `#/cameras/${encodeURIComponent(REAR)}?tab=objects`,
      before: (d) => {
        Object.assign(d.cams.find((c) => c.id === REAR)!.config.objectDetection!, { enabled: true, model: 'gamepieces-RKNN-YOLO11-640x640-algae_coral' });
      },
    });
    await pump(2000);
    const list = await screen.findByRole('list', { name: 'Objects in view' });
    const first = within(list).getAllByRole('listitem')[0]!;
    expect(first).toHaveTextContent('no position');
    expect(first).toHaveTextContent('no bearing');
    expect(within(card('Objects in view')).getByText(/No bearings or positions: the camera is not calibrated/)).toBeInTheDocument();
    expect(within(card('Detector status')).getByText(/not calibrated for its resolution/)).toBeInTheDocument();
  });

  it('unavailable NPU: the reason is shown with the settings and in the readout, and the list is empty', async () => {
    const { pump } = await setup({
      hash: OBJ,
      before: (d) => {
        d.npuMode = 'unavailable';
      },
    });
    await pump(600);
    expect(screen.getByText('No usable NPU on this coprocessor')).toBeInTheDocument();
    const st = card('Detector status');
    expect(within(st).getByText('Unavailable')).toBeInTheDocument();
    expect(within(st).getByText('librknnrt.so not found (looked in /opt/orion/lib, /usr/lib)')).toBeInTheDocument();
    expect(within(st).queryByRole('table')).not.toBeInTheDocument();
    expect(within(card('Objects in view')).getByText('Nothing to list while the detector is not running.')).toBeInTheDocument();
    // the settings stay editable
    expect(screen.getByLabelText('Confidence')).toBeEnabled();
  });

  it('a model that fails to load shows the daemon’s error', async () => {
    const { pump } = await setup({
      hash: OBJ,
      before: (d) => {
        d.npuMode = 'error';
      },
    });
    await pump(600);
    const st = card('Detector status');
    expect(within(st).getByText('Error')).toBeInTheDocument();
    expect(within(st).getByRole('alert')).toHaveTextContent(/rknn_init failed \(-6\)/);
  });

  it('enabled without a model: unavailable because no model is selected', async () => {
    const { pump } = await setup({
      hash: OBJ,
      before: (d) => {
        d.cams.find((c) => c.id === FRONT)!.config.objectDetection!.model = '';
      },
    });
    await pump(600);
    expect(within(card('Detector status')).getByText('No model is selected.')).toBeInTheDocument();
    expect(screen.getByText('Nothing is detected until a model is selected.')).toBeInTheDocument();
  });

  it('warnings from the daemon are listed', async () => {
    const { pump } = await setup({
      hash: OBJ,
      before: (d) => {
        d.objectWarnings = ['the model is not quantized: inference runs about 3 times slower'];
      },
    });
    await pump(1500);
    expect(within(screen.getByRole('list', { name: 'Object detection warnings' })).getByText('the model is not quantized: inference runs about 3 times slower')).toBeInTheDocument();
  });

  it('off: the readout and the list say so', async () => {
    const { pump } = await setup({ hash: `#/cameras/${encodeURIComponent(REAR)}?tab=objects` });
    await pump(600);
    expect(screen.getByRole('switch', { name: 'Detect objects' })).not.toBeChecked();
    expect(within(card('Detector status')).getByText(/^Off\. Switch on/)).toBeInTheDocument();
    expect(within(card('Objects in view')).getByText('Object detection is off on this camera.')).toBeInTheDocument();
  });
});

describe('preview: objects overlay switch', () => {
  it('is offered only on a camera that detects objects, and remembers the choice', async () => {
    const { pump } = await setup({ hash: '#/' });
    await pump(1500);
    const frontCard = await screen.findByRole('region', { name: 'Camera front' });
    const rearCard = screen.getByRole('region', { name: 'Camera rear' });
    const toggle = within(frontCard).getByRole('button', { name: 'Objects' });
    expect(within(frontCard).getByRole('group', { name: 'Object overlay' })).toContainElement(toggle);
    expect(toggle).toHaveAttribute('aria-pressed', 'true');
    expect(frontCard.querySelector('canvas')).toHaveAttribute('data-objects', 'on');
    expect(within(rearCard).queryByRole('button', { name: 'Objects' })).not.toBeInTheDocument();
    expect(rearCard.querySelector('canvas')).toHaveAttribute('data-objects', 'off');
    // the 2D / 3D switch is still there, next to it
    expect(within(frontCard).getByRole('group', { name: 'Tag overlay' })).toBeInTheDocument();
    await act(async () => toggle.click());
    expect(toggle).toHaveAttribute('aria-pressed', 'false');
    expect(frontCard.querySelector('canvas')).toHaveAttribute('data-objects', 'off');
    expect(window.localStorage.getItem('orion.preview.objectOverlay')).toBe('0');
    await act(async () => toggle.click());
    expect(window.localStorage.getItem('orion.preview.objectOverlay')).toBe('1');
  });
});

describe('overview: object detection per camera', () => {
  it('shows objects in view and the rate on a camera that detects, nothing on one that does not', async () => {
    const { pump } = await setup({ hash: '#/' });
    await pump(1500);
    const frontCard = await screen.findByRole('region', { name: 'Camera front' });
    const line = frontCard.querySelector('.cam-objects')!;
    expect(line).toHaveTextContent(/^Objects \d+ in view · \d+\.\d fps$/);
    expect(screen.getByRole('region', { name: 'Camera rear' }).querySelector('.cam-objects')).toBeNull();
  });

  it('says why when the detector is not running', async () => {
    const { daemon, pump } = await setup({
      hash: '#/',
      before: (d) => {
        d.npuMode = 'unavailable';
      },
    });
    await pump(600);
    const frontCard = await screen.findByRole('region', { name: 'Camera front' });
    expect(frontCard.querySelector('.cam-objects')).toHaveTextContent('Object detection unavailable');
    expect(frontCard.querySelector('.cam-objects')).toHaveTextContent('librknnrt.so not found');
    daemon.npuMode = 'error';
    await pump(600);
    expect(frontCard.querySelector('.cam-objects')).toHaveTextContent('Object detection error');
    expect(frontCard.querySelector('.cam-objects')).toHaveTextContent(/rknn_init failed/);
  });
});

describe('an older daemon without object detection', () => {
  const old = (d: MockDaemon) => {
    d.objectsSupported = false;
  };

  it('camera page: the Objects tab explains, asks for no models and saves nothing about it', async () => {
    const { daemon, user, pump } = await setup({ hash: OBJ, before: old });
    await pump(600);
    expect(await screen.findByText(/Object detection is not available: this oriond is too old/)).toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: 'Detect objects' })).not.toBeInTheDocument();
    expect(screen.queryByRole('heading', { name: 'Detector status' })).not.toBeInTheDocument();
    expect(screen.queryByRole('button', { name: 'Objects' })).not.toBeInTheDocument(); // no overlay switch
    expect(calls(daemon, 'GET', '/models')).toHaveLength(0);
    // the rest of the page still saves, without an objectDetection key
    await user.click(screen.getByRole('tab', { name: 'Mounting & pose' }));
    const dist = screen.getByLabelText('Max tag distance (m)');
    await user.clear(dist);
    await user.type(dist, '7');
    await user.click(save());
    await waitFor(() => expect(configPuts(daemon)).toHaveLength(1));
    expect(configPuts(daemon)[0]!.body).toEqual({ pose: { maxTagDistanceM: 7 } });
  });

  it('overview and settings: no object line, and the Models tab says what is missing', async () => {
    const { user, pump } = await setup({ hash: '#/', before: old });
    await pump(600);
    const frontCard = await screen.findByRole('region', { name: 'Camera front' });
    expect(frontCard.querySelector('.cam-objects')).toBeNull();
    await user.click(screen.getByRole('link', { name: 'Settings' }));
    await user.click(await screen.findByRole('tab', { name: 'Models' }));
    expect(await screen.findByText(/Models cannot be managed here: this oriond is too old/)).toBeInTheDocument();
    expect(screen.getByText(/does not report the NPU/)).toBeInTheDocument();
    expect(screen.queryByRole('button', { name: 'Upload model' })).not.toBeInTheDocument();
  });

  it('nothing crashes on a status with nulls where numbers are expected', async () => {
    const { daemon, es, pump } = await setup({ hash: OBJ });
    await pump(600);
    const status = JSON.parse(JSON.stringify(daemon.statusJson()));
    const cam = status.cameras.find((c: { id: string }) => c.id === FRONT);
    cam.objectDetection = { state: 'running', error: null, model: null, layout: null, inputWidth: null, inputHeight: null, quantized: null, numClasses: null, input: null, workers: null, cores: null, fps: null, objects: null, preprocessMs: null, inferenceMs: null, postprocessMs: null, latencyMs: null, latencyP99Ms: null, counters: null, warnings: null };
    status.npu = { available: true, reason: null, worker: null, library: null, runtime: null, driver: null, cores: 3, loadPercent: null, mock: false };
    await act(async () => es().emit('status', status));
    await act(async () => es().emit('objects', { camera: FRONT, seq: 1, width: 1600, height: 1200, calibrated: false, objects: [{ classId: 0, label: '', confidence: 0.5, trackId: 1, ageFrames: 1, box: [1, 2, 3, 4], clipped: false, yawDeg: null, elevationDeg: null, robot: null, distanceM: null, rangeStdM: null, method: null, field: null }] }));
    expect(within(card('Detector status')).getByText('Running')).toBeInTheDocument();
    expect(await screen.findByText('class 0')).toBeInTheDocument();
  });
});

describe('settings: object detection models', () => {
  it('lists the models with their facts and the cameras that use them', async () => {
    const { pump } = await setup({ hash: MODELS });
    await pump(600);
    const list = await screen.findByRole('list', { name: 'Models' });
    const [game, notes] = within(list).getAllByRole('listitem');
    expect(game).toHaveTextContent('Game pieces 2025');
    expect(game).toHaveTextContent(GAME);
    expect(game).toHaveTextContent(/YOLO11 · 640 × 640 · 9\.8\sMB/);
    expect(game).toHaveTextContent('2 labels: algae, coral');
    expect(game).toHaveTextContent('Object sizes set · Used by front');
    expect(notes).toHaveTextContent(/YOLOv8 · 640 × 640 · 4\.3\sMB/);
    expect(notes).toHaveTextContent('1 label: note');
    expect(notes).toHaveTextContent('No object sizes set · Not used by any camera');
    expect(within(game!).getByRole('link', { name: 'Download Game pieces 2025' })).toHaveAttribute('href', `/api/v1/models/${GAME}/file`);
  });

  it('a model a camera uses cannot be deleted, and the row says why', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    const del = await screen.findByRole('button', { name: 'Delete Game pieces 2025' });
    expect(del).toBeDisabled();
    expect(del).toHaveAccessibleDescription('Cannot be deleted while front uses it. Select another model on that camera first.');
    await user.click(del);
    expect(screen.queryByRole('alertdialog')).not.toBeInTheDocument();
    expect(calls(daemon, 'DELETE', '/models')).toHaveLength(0);
    // it becomes deletable once the camera lets go of it (the live status says so)
    daemon.handle({ method: 'PUT', path: `/api/v1/cameras/${encodeURIComponent(FRONT)}/config`, query: new URLSearchParams(), body: { objectDetection: { model: NOTES } } });
    await pump(600);
    await waitFor(() => expect(screen.getByRole('button', { name: 'Delete Game pieces 2025' })).toBeEnabled());
    expect(screen.getByRole('button', { name: `Delete ${NOTES}` })).toBeDisabled();
  });

  it('deletes an unused model after a confirmation', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await user.click(await screen.findByRole('button', { name: `Delete ${NOTES}` }));
    const dialog = screen.getByRole('alertdialog', { name: `Delete ${NOTES}?` });
    expect(calls(daemon, 'DELETE', '/models')).toHaveLength(0);
    await user.click(within(dialog).getByRole('button', { name: 'Cancel' }));
    expect(screen.queryByRole('alertdialog')).not.toBeInTheDocument();
    expect(calls(daemon, 'DELETE', '/models')).toHaveLength(0);
    await user.click(screen.getByRole('button', { name: `Delete ${NOTES}` }));
    await user.click(within(screen.getByRole('alertdialog')).getByRole('button', { name: 'Delete model' }));
    await waitFor(() => expect(calls(daemon, 'DELETE', `/models/${NOTES}`)).toHaveLength(1));
    await waitFor(() => expect(screen.queryByRole('alertdialog')).not.toBeInTheDocument());
    expect(within(screen.getByRole('list', { name: 'Models' })).getAllByRole('listitem')).toHaveLength(1);
    expect(daemon.models.map((m) => m.id)).toEqual([GAME]);
  });

  it('a delete the daemon refuses keeps the dialog open with its message', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await user.click(await screen.findByRole('button', { name: `Delete ${NOTES}` }));
    // another dashboard selected the model on a camera in the meantime
    daemon.cams.find((c) => c.id === REAR)!.config.objectDetection!.model = NOTES;
    await user.click(within(screen.getByRole('alertdialog')).getByRole('button', { name: 'Delete model' }));
    expect(await within(screen.getByRole('alertdialog')).findByRole('alert')).toHaveTextContent('model is selected on camera rear');
    expect(daemon.models).toHaveLength(2);
  });

  it('edits the object sizes of a model and sends only the sizes', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await user.click(await screen.findByRole('button', { name: `Edit ${NOTES}` }));
    const dialog = screen.getByRole('dialog', { name: `Edit ${NOTES}` });
    const saveModel = within(dialog).getByRole('button', { name: 'Save model' });
    expect(saveModel).toBeDisabled(); // nothing changed yet
    expect(within(dialog).getByText(/The real size of each object in metres/)).toBeInTheDocument();
    const width = within(dialog).getByRole('textbox', { name: 'note: Width (m)' });
    const height = within(dialog).getByRole('textbox', { name: 'note: Height (m)' });
    expect(width).toHaveValue('');
    await user.type(width, '12');
    expect(width).toHaveAttribute('aria-invalid', 'true');
    expect(within(dialog).getByRole('alert')).toHaveTextContent('Sizes are from 0 to 10 m');
    expect(saveModel).toBeDisabled();
    await user.clear(width);
    await user.type(width, '0.36');
    await user.type(height, '0.05');
    expect(saveModel).toBeEnabled();
    await user.click(saveModel);
    await waitFor(() => expect(calls(daemon, 'PUT', `/models/${NOTES}`)).toHaveLength(1));
    expect(calls(daemon, 'PUT', `/models/${NOTES}`)[0]!.body).toEqual({ classes: [{ widthM: 0.36, heightM: 0.05, centerHeightM: null }] });
    await waitFor(() => expect(screen.queryByRole('dialog')).not.toBeInTheDocument());
    expect(within(screen.getByRole('list', { name: 'Models' })).getAllByRole('listitem')[1]).toHaveTextContent('Object sizes set');
  });

  it('edits name, version and labels; a size can be cleared again', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await user.click(await screen.findByRole('button', { name: 'Edit Game pieces 2025' }));
    const dialog = screen.getByRole('dialog', { name: 'Edit Game pieces 2025' });
    expect(within(dialog).getByRole('textbox', { name: 'algae: Width (m)' })).toHaveValue('0.41');
    expect(within(dialog).getByRole('textbox', { name: 'coral: Height (m)' })).toHaveValue('0.11');
    const name = within(dialog).getByLabelText('Name');
    await user.clear(name);
    expect(within(dialog).getByText('Enter a name')).toBeInTheDocument();
    await user.type(name, 'Reefscape');
    await user.selectOptions(within(dialog).getByLabelText('YOLO version'), 'yolov8');
    await user.type(within(dialog).getByLabelText('Labels'), '{Enter}robot');
    expect(within(dialog).getByRole('group', { name: 'Size of robot' })).toBeInTheDocument();
    await user.clear(within(dialog).getByRole('textbox', { name: 'coral: Width (m)' }));
    await user.type(within(dialog).getByRole('textbox', { name: 'algae: Centre height (m)' }), '0,2');
    await user.click(within(dialog).getByRole('button', { name: 'Save model' }));
    await waitFor(() => expect(calls(daemon, 'PUT', `/models/${GAME}`)).toHaveLength(1));
    expect(calls(daemon, 'PUT', `/models/${GAME}`)[0]!.body).toEqual({
      name: 'Reefscape',
      version: 'yolov8',
      labels: ['algae', 'coral', 'robot'],
      classes: [
        { widthM: 0.41, heightM: 0.41, centerHeightM: 0.2 },
        { widthM: null, heightM: 0.11, centerHeightM: null },
        { widthM: null, heightM: null, centerHeightM: null },
      ],
    });
    expect(await screen.findByText('Model saved')).toBeInTheDocument();
    expect(screen.getAllByRole('listitem').find((li) => li.textContent!.includes('Reefscape'))).toHaveTextContent('3 labels: algae, coral, robot');
  });

  it('shows a save the daemon rejects inside the dialog', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await user.click(await screen.findByRole('button', { name: `Edit ${NOTES}` }));
    const dialog = screen.getByRole('dialog');
    await user.type(within(dialog).getByRole('textbox', { name: 'note: Width (m)' }), '0.36');
    daemon.faults.push({ match: '/models/', method: 'PUT', once: true, res: { status: 400, json: { error: { code: 'invalid', message: 'classes[0].widthM: must be null or a number in [0, 10]' } } } });
    await user.click(within(dialog).getByRole('button', { name: 'Save model' }));
    expect(await within(dialog).findByRole('alert')).toHaveTextContent('classes[0].widthM: must be null or a number in [0, 10]');
    expect(within(dialog).getByRole('textbox', { name: 'note: Width (m)' })).toHaveValue('0.36');
  });

  it('with no models it says so and still offers the upload', async () => {
    const { pump } = await setup({
      hash: MODELS,
      before: (d) => {
        d.models = [];
        d.cams.find((c) => c.id === FRONT)!.config.objectDetection!.model = '';
      },
    });
    await pump(600);
    expect(await screen.findByText('No models on this coprocessor')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Upload model' })).toBeEnabled();
  });
});

describe('settings: model upload', () => {
  const uploads = (d: MockDaemon) => calls(d, 'POST', '/models').map((c) => new URLSearchParams(c.query));

  it('prefills from a PhotonVision 2025 file name and its labels file, and uploads the raw file', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await screen.findByRole('button', { name: 'Upload model' });
    await user.upload(picker(), [labelsFile('cubes-640-480-yolov8n-labels.txt', 'cube\r\ncone\n'), rknn('cubes-640-480-yolov8n.rknn')]);
    const dialog = await screen.findByRole('dialog', { name: 'Upload a model' });
    expect(within(dialog).getByText('cubes-640-480-yolov8n.rknn')).toBeInTheDocument();
    expect(within(dialog).getByTestId('prefill-note')).toHaveTextContent('Read from the file name (PhotonVision 2025 naming): YOLOv8, 640 × 480 input.');
    expect(within(dialog).getByLabelText('Name')).toHaveValue('cubes');
    expect(within(dialog).getByLabelText('YOLO version')).toHaveValue('yolov8');
    await waitFor(() => expect(within(dialog).getByLabelText('Labels')).toHaveValue('cube\ncone'));
    expect(within(dialog).getByText(/Read from cubes-640-480-yolov8n-labels\.txt\./)).toBeInTheDocument();
    // everything stays editable
    const name = within(dialog).getByLabelText('Name');
    await user.clear(name);
    await user.type(name, 'Cubes and cones');
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    await waitFor(() => expect(uploads(daemon)).toHaveLength(1));
    expect(Object.fromEntries(uploads(daemon)[0]!)).toEqual({ filename: 'cubes-640-480-yolov8n.rknn', name: 'Cubes and cones', version: 'yolov8', labels: 'cube,cone', width: '640', height: '480' });
    const sent = FakeXMLHttpRequest.sent[0]!;
    expect(sent.method).toBe('POST');
    expect(sent.url.pathname).toBe('/api/v1/models');
    expect(sent.headers['Content-Type']).toBe('application/octet-stream');
    expect(sent.bytes).toBe(13); // the file itself, not a form
    await waitFor(() => expect(screen.queryByRole('dialog')).not.toBeInTheDocument());
    expect(await screen.findByText('Uploaded Cubes and cones. Select it on a camera to use it.')).toBeInTheDocument();
    const rows = within(screen.getByRole('list', { name: 'Models' })).getAllByRole('listitem');
    expect(rows).toHaveLength(3);
    expect(rows[2]).toHaveTextContent('Cubes and cones');
    expect(rows[2]).toHaveTextContent('2 labels: cube, cone');
    expect(daemon.models.at(-1)).toMatchObject({ id: 'cubes-640-480-yolov8n', version: 'yolov8', width: 640, height: 480, labels: ['cube', 'cone'] });
  });

  it('prefills version, size and labels from a PhotonVision export name', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await screen.findByRole('button', { name: 'Upload model' });
    await user.upload(picker(), rknn('reef-RKNN-YOLO11-640x640-algae_coral_cage.rknn'));
    const dialog = await screen.findByRole('dialog', { name: 'Upload a model' });
    expect(within(dialog).getByTestId('prefill-note')).toHaveTextContent('Read from the file name (a PhotonVision export name): YOLO11, 640 × 640 input, 3 labels.');
    expect(within(dialog).getByLabelText('Name')).toHaveValue('reef');
    expect(within(dialog).getByLabelText('YOLO version')).toHaveValue('yolo11');
    expect(within(dialog).getByLabelText('Labels')).toHaveValue('algae\ncoral\ncage');
    // the user corrects a label before uploading
    const labels = within(dialog).getByLabelText('Labels');
    await user.clear(labels);
    await user.type(labels, 'algae{Enter}coral{Enter}barge');
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    await waitFor(() => expect(uploads(daemon)).toHaveLength(1));
    expect(uploads(daemon)[0]!.get('labels')).toBe('algae,coral,barge');
    expect(uploads(daemon)[0]!.get('version')).toBe('yolo11');
  });

  it('a name that follows neither convention asks for the version before anything is sent', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await screen.findByRole('button', { name: 'Upload model' });
    await user.upload(picker(), rknn('best.rknn'));
    const dialog = await screen.findByRole('dialog', { name: 'Upload a model' });
    expect(within(dialog).getByTestId('prefill-note')).toHaveTextContent('This file name follows neither PhotonVision naming');
    expect(within(dialog).getByLabelText('Name')).toHaveValue('best');
    expect(within(dialog).getByLabelText('YOLO version')).toHaveValue('');
    expect(within(dialog).getByLabelText('Labels')).toHaveValue('');
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    expect(within(dialog).getByText('Choose the YOLO version this model was exported from')).toBeInTheDocument();
    expect(uploads(daemon)).toHaveLength(0);
    await user.selectOptions(within(dialog).getByLabelText('YOLO version'), 'yolov5');
    await user.type(within(dialog).getByLabelText('Labels'), 'cone, cube');
    expect(within(dialog).getByText(/contains a comma/)).toBeInTheDocument();
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    expect(uploads(daemon)).toHaveLength(0);
    await user.clear(within(dialog).getByLabelText('Labels'));
    await user.type(within(dialog).getByLabelText('Labels'), 'cone{Enter}cube');
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    await waitFor(() => expect(uploads(daemon)).toHaveLength(1));
    // no size in the name: none is sent, the daemon reads it from the model
    expect(Object.fromEntries(uploads(daemon)[0]!)).toEqual({ filename: 'best.rknn', name: 'best', version: 'yolov5', labels: 'cone,cube' });
  });

  it('409: asks before replacing, then sends the same upload with replace=1', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await screen.findByRole('button', { name: 'Upload model' });
    await user.upload(picker(), rknn(`${NOTES}.rknn`, 'RKNN-a-newer-build'));
    const dialog = await screen.findByRole('dialog', { name: 'Upload a model' });
    await user.type(within(dialog).getByLabelText('Labels'), 'note');
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    expect(await within(dialog).findByText('A model from a file with this name is already here')).toBeInTheDocument();
    expect(uploads(daemon)).toHaveLength(1);
    expect(uploads(daemon)[0]!.has('replace')).toBe(false);
    expect(daemon.models.find((m) => m.id === NOTES)!.sizeBytes).toBe(4_317_184); // not replaced yet
    expect(within(dialog).queryByRole('button', { name: 'Upload' })).not.toBeInTheDocument();
    await user.click(within(dialog).getByRole('button', { name: 'Replace model' }));
    await waitFor(() => expect(uploads(daemon)).toHaveLength(2));
    expect(uploads(daemon)[1]!.get('replace')).toBe('1');
    expect(uploads(daemon)[1]!.get('filename')).toBe(`${NOTES}.rknn`);
    await waitFor(() => expect(screen.queryByRole('dialog')).not.toBeInTheDocument());
    expect(await screen.findByText(/^Replaced notes/)).toBeInTheDocument();
    expect(daemon.models).toHaveLength(2);
    expect(daemon.models.find((m) => m.id === NOTES)!.sizeBytes).toBe(18);
    expect(within(screen.getByRole('list', { name: 'Models' })).getAllByRole('listitem')).toHaveLength(2);
  });

  it('409: cancelling replaces nothing', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await screen.findByRole('button', { name: 'Upload model' });
    await user.upload(picker(), rknn(`${NOTES}.rknn`));
    const dialog = await screen.findByRole('dialog', { name: 'Upload a model' });
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    await within(dialog).findByRole('button', { name: 'Replace model' });
    await user.click(within(dialog).getByRole('button', { name: 'Cancel' }));
    expect(screen.queryByRole('dialog')).not.toBeInTheDocument();
    expect(uploads(daemon)).toHaveLength(1);
    expect(daemon.models.find((m) => m.id === NOTES)!.sizeBytes).toBe(4_317_184);
  });

  it('a server error is shown in the dialog, which stays open for another try', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await screen.findByRole('button', { name: 'Upload model' });
    await user.upload(picker(), rknn('broken-640-640-yolov8n.rknn', 'this is not a model'));
    const dialog = await screen.findByRole('dialog', { name: 'Upload a model' });
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    expect(await within(dialog).findByRole('alert')).toHaveTextContent('the file is not an RKNN model (no RKNN header)');
    expect(daemon.models).toHaveLength(2);
    expect(within(dialog).getByRole('button', { name: 'Upload' })).toBeEnabled();
    // a full disk reads the same way
    daemon.faults.push({ match: '/models', method: 'POST', once: true, res: { status: 507, json: { error: { code: 'disk_full', message: 'not enough free space to store the model' } } } });
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    expect(await within(dialog).findByText('not enough free space to store the model')).toBeInTheDocument();
    expect(screen.getByRole('dialog', { name: 'Upload a model' })).toBeInTheDocument();
  });

  it('shows the progress of the upload while it runs', async () => {
    const { daemon, user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await screen.findByRole('button', { name: 'Upload model' });
    let release: () => void = () => {};
    FakeXMLHttpRequest.gate = new Promise<void>((r) => (release = r));
    await user.upload(picker(), rknn('cubes-640-640-yolov8n.rknn'));
    const dialog = await screen.findByRole('dialog', { name: 'Upload a model' });
    await user.click(within(dialog).getByRole('button', { name: 'Upload' }));
    const bar = await within(dialog).findByRole('progressbar', { name: 'Model upload' });
    await waitFor(() => expect(bar).toHaveAttribute('aria-valuenow', '50'));
    expect(within(dialog).getByText(/Uploading…/)).toBeInTheDocument();
    expect(within(dialog).getByRole('button', { name: 'Cancel' })).toBeDisabled();
    expect(daemon.models).toHaveLength(2);
    release(); // the fake request wraps its own completion in act(); a second act() here would overlap it
    await waitFor(() => expect(screen.queryByRole('dialog')).not.toBeInTheDocument());
    expect(daemon.models).toHaveLength(3);
  });

  it('a selection without a model file is refused with a reason', async () => {
    const { user, pump } = await setup({ hash: MODELS });
    await pump(600);
    await screen.findByRole('button', { name: 'Upload model' });
    await user.upload(picker(), labelsFile('cubes-640-640-yolov8n-labels.txt', 'cube\n'));
    expect(await screen.findByRole('alert')).toHaveTextContent('Pick the .rknn model file. A labels .txt file can be picked together with it.');
    expect(screen.queryByRole('dialog')).not.toBeInTheDocument();
  });
});

describe('settings: NPU status', () => {
  it('shows paths, versions and a load bar per core', async () => {
    const { pump } = await setup({ hash: MODELS });
    await pump(1500);
    const npu = card('NPU');
    expect(within(npu).getByText('Available')).toBeInTheDocument();
    const row = (k: string) => within(npu).getByText(k).parentElement!;
    expect(row('Worker program')).toHaveTextContent('/opt/orion/bin/orion-npu');
    expect(row('Runtime library')).toHaveTextContent('/opt/orion/lib/librknnrt.so');
    expect(row('Runtime version')).toHaveTextContent('2.3.2');
    expect(row('Driver version')).toHaveTextContent('0.9.8');
    const meters = within(npu).getAllByRole('meter');
    expect(meters.map((m) => m.getAttribute('aria-label'))).toEqual(['NPU core 0 load', 'NPU core 1 load', 'NPU core 2 load']);
    expect(Number(meters[0]!.getAttribute('aria-valuenow'))).toBeGreaterThan(0);
    expect(within(npu).queryByText(/Test runtime/)).not.toBeInTheDocument();
  });

  it('unavailable: says why and what was not found; no load bars', async () => {
    const { pump } = await setup({
      hash: MODELS,
      before: (d) => {
        d.npuMode = 'unavailable';
      },
    });
    await pump(600);
    const npu = card('NPU');
    expect(within(npu).getByText('Not available')).toBeInTheDocument();
    expect(within(npu).getByText('librknnrt.so not found (looked in /opt/orion/lib, /usr/lib)')).toBeInTheDocument();
    expect(within(npu).getByText('Runtime library').parentElement).toHaveTextContent('not found');
    expect(within(npu).getByText('Runtime version').parentElement).toHaveTextContent('—');
    expect(within(npu).queryByRole('meter')).not.toBeInTheDocument();
  });

  it('says clearly when the runtime is a test double, and when the load cannot be read', async () => {
    const { pump } = await setup({
      hash: MODELS,
      before: (d) => {
        d.npuMock = true;
        d.npuLoadReadable = false;
      },
    });
    await pump(600);
    const npu = card('NPU');
    expect(within(npu).getByRole('note')).toHaveTextContent('Test runtime, not a real NPU');
    expect(within(npu).getByText('Load per core cannot be read on this system.')).toBeInTheDocument();
    expect(within(npu).queryByRole('meter')).not.toBeInTheDocument();
  });
});
