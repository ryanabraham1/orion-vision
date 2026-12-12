import { describe, expect, it } from 'vitest';
import { modelUploadQuery } from '../api/client';
import type { Model } from '../api/types';
import { labelsFileFor, labelsProblem, modelPatch, parseLabels, parseModelFileName, sizeValue, sortPickedFiles, toModelForm, validateModelForm, withLabels } from './models';
import { modelIdFor } from '../../mock/daemon';

describe('model file names', () => {
  it('reads the PhotonVision 2025 convention: name-width-height-version.rknn', () => {
    expect(parseModelFileName('note-640-640-yolov8n.rknn')).toEqual({ name: 'note', version: 'yolov8', width: 640, height: 640, labels: null, convention: 'photon2025' });
    expect(parseModelFileName('algae-coral-v2-320-240-yolov5s.rknn')).toEqual({ name: 'algae-coral-v2', version: 'yolov5', width: 320, height: 240, labels: null, convention: 'photon2025' });
    expect(parseModelFileName('reef-640-640-yolo11n.rknn')).toMatchObject({ name: 'reef', version: 'yolo11', convention: 'photon2025' });
    expect(parseModelFileName('reef-640-640-yolov11s.RKNN')).toMatchObject({ name: 'reef', version: 'yolo11', width: 640, height: 640 });
    expect(parseModelFileName('C:\\models\\reef-640-480-YOLOV8N.rknn')).toMatchObject({ name: 'reef', version: 'yolov8', width: 640, height: 480 });
  });

  it('reads the PhotonVision export convention: name-RKNN-VERSION-WxH-label1_label2.rknn', () => {
    expect(parseModelFileName('gamepieces-RKNN-YOLO11-640x640-algae_coral.rknn')).toEqual({ name: 'gamepieces', version: 'yolo11', width: 640, height: 640, labels: ['algae', 'coral'], convention: 'photonExport' });
    expect(parseModelFileName('my-model-RKNN-YOLOV8-640x480-note.rknn')).toEqual({ name: 'my-model', version: 'yolov8', width: 640, height: 480, labels: ['note'], convention: 'photonExport' });
    expect(parseModelFileName('cones-rknn-yolov5-320x320-cone_cube_robot.rknn')).toMatchObject({ name: 'cones', version: 'yolov5', labels: ['cone', 'cube', 'robot'], convention: 'photonExport' });
  });

  it('gives only the name for a file that follows neither convention', () => {
    const none = { version: null, width: 0, height: 0, labels: null, convention: null };
    expect(parseModelFileName('best.rknn')).toEqual({ name: 'best', ...none });
    expect(parseModelFileName('note-640-yolov8n.rknn')).toEqual({ name: 'note-640-yolov8n', ...none }); // one size only
    expect(parseModelFileName('note-640-640-resnet50.rknn')).toEqual({ name: 'note-640-640-resnet50', ...none }); // not a YOLO version
    expect(parseModelFileName('thing-RKNN-YOLOV9-640x640-a_b.rknn')).toEqual({ name: 'thing-RKNN-YOLOV9-640x640-a_b', ...none }); // a version oriond cannot read
    expect(parseModelFileName('note-640-640-yolov8n.onnx')).toEqual({ name: 'note-640-640-yolov8n.onnx', ...none }); // not an .rknn file
    expect(parseModelFileName('')).toEqual({ name: '', ...none });
  });

  it('derives the model id from the file name the way the mock daemon does', () => {
    expect(modelIdFor('note-640-640-yolov8n.rknn')).toBe('note-640-640-yolov8n');
    expect(modelIdFor('my model (v2).rknn')).toMatch(/^[A-Za-z0-9._-]{1,64}$/);
  });
});

describe('labels files', () => {
  it('names the labels file of a model and parses one label per line', () => {
    expect(labelsFileFor('note-640-640-yolov8n.rknn')).toBe('note-640-640-yolov8n-labels.txt');
    expect(parseLabels('algae\r\ncoral\n\n  robot  \n')).toEqual(['algae', 'coral', 'robot']);
    expect(parseLabels('\uFEFFnote\n')).toEqual(['note']); // a byte-order mark from a Windows editor
    expect(parseLabels('')).toEqual([]);
  });

  it('refuses a label with a comma: labels are comma-separated in the upload request', () => {
    expect(labelsProblem(['algae', 'coral'])).toBeUndefined();
    expect(labelsProblem(['algae, coral'])).toMatch(/comma/);
    expect(labelsProblem(['x'.repeat(65)])).toMatch(/64/);
  });

  it('sorts a file-picker selection into the model and its labels file', () => {
    const f = (name: string) => new File(['x'], name);
    const model = f('note-640-640-yolov8n.rknn');
    const labels = f('note-640-640-yolov8n-labels.txt');
    expect(sortPickedFiles([labels, model])).toEqual({ model, labels, problem: undefined });
    expect(sortPickedFiles([model])).toEqual({ model, labels: null, problem: undefined });
    // the matching labels file wins over another text file
    expect(sortPickedFiles([f('other.txt'), labels, model]).labels).toBe(labels);
    expect(sortPickedFiles([labels])).toMatchObject({ model: null, problem: expect.stringMatching(/\.rknn/) });
    expect(sortPickedFiles([model, f('b.rknn')])).toMatchObject({ model: null, problem: 'Pick one .rknn file at a time.' });
    expect(sortPickedFiles([model, f('photo.png')]).problem).toMatch(/photo\.png/);
  });
});

describe('upload request', () => {
  it('puts the metadata in the query: labels comma-joined, size only when known, replace only when asked', () => {
    expect(modelUploadQuery({ filename: 'note-640-640-yolov8n.rknn', name: ' Notes ', version: 'yolov8', labels: ['note', 'robot'], width: 640, height: 640 })).toEqual({ filename: 'note-640-640-yolov8n.rknn', name: 'Notes', version: 'yolov8', labels: 'note,robot', width: 640, height: 640, replace: undefined });
    const bare = modelUploadQuery({ filename: 'best.rknn', version: 'yolo11', width: 0, height: 0, replace: true });
    expect(bare).toMatchObject({ filename: 'best.rknn', version: 'yolo11', replace: 1 });
    expect(bare.width).toBeUndefined();
    expect(bare.height).toBeUndefined();
    expect(bare.name).toBeUndefined();
  });
});

const MODEL: Model = { id: 'gp', name: 'Game pieces', family: 'rknn', version: 'yolo11', width: 640, height: 640, labels: ['algae', 'coral'], classes: [{ widthM: 0.41, heightM: 0.41, centerHeightM: null }, { widthM: null, heightM: null, centerHeightM: null }], sizeBytes: 100, usedBy: [] };

describe('model edit form', () => {
  it('sends nothing when nothing changed, and only the changed parts otherwise', () => {
    const form = toModelForm(MODEL);
    expect(form.classes[0]).toEqual({ widthM: '0.41', heightM: '0.41', centerHeightM: '' });
    expect(modelPatch(form, MODEL)).toEqual({});
    expect(modelPatch({ ...form, name: 'Reef pieces ' }, MODEL)).toEqual({ name: 'Reef pieces' });
    expect(modelPatch({ ...form, version: 'yolov8' }, MODEL)).toEqual({ version: 'yolov8' });
    const sized = { ...form, classes: [form.classes[0]!, { widthM: '0,3', heightM: '0.11', centerHeightM: '0.055' }] };
    expect(modelPatch(sized, MODEL)).toEqual({
      classes: [
        { widthM: 0.41, heightM: 0.41, centerHeightM: null },
        { widthM: 0.3, heightM: 0.11, centerHeightM: 0.055 },
      ],
    });
  });

  it('keeps the sizes with their class number when labels are added or removed', () => {
    const form = toModelForm(MODEL);
    const more = withLabels(form, 'algae\ncoral\nrobot');
    expect(more.classes).toHaveLength(3);
    expect(more.classes[0]).toEqual(form.classes[0]);
    expect(more.classes[2]).toEqual({ widthM: '', heightM: '', centerHeightM: '' });
    expect(modelPatch(more, MODEL)).toEqual({ labels: ['algae', 'coral', 'robot'], classes: [MODEL.classes[0], MODEL.classes[1], { widthM: null, heightM: null, centerHeightM: null }] });
    expect(modelPatch(withLabels(form, 'algae'), MODEL)).toEqual({ labels: ['algae'], classes: [MODEL.classes[0]] });
  });

  it('validates sizes: empty is "not set", otherwise 0 to 10 m', () => {
    expect(sizeValue('')).toEqual({ n: null });
    expect(sizeValue(' 0.36 ')).toEqual({ n: 0.36 });
    expect(sizeValue('0,36')).toEqual({ n: 0.36 });
    expect(sizeValue('10')).toEqual({ n: 10 });
    expect(sizeValue('10.5').error).toBeTruthy();
    expect(sizeValue('-1').error).toBeTruthy();
    expect(sizeValue('big').error).toBeTruthy();
    const form = toModelForm(MODEL);
    const bad = validateModelForm({ ...form, name: ' ', classes: [{ widthM: 'x', heightM: '', centerHeightM: '11' }, form.classes[1]!] });
    expect(bad.name).toBe('Enter a name');
    expect(Object.keys(bad.sizes)).toEqual(['0.widthM', '0.centerHeightM']);
    expect(validateModelForm({ ...form, labels: '' }).labels).toBeUndefined(); // a model may have no labels
  });
});
