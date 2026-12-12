import { screen, waitFor, within } from '@testing-library/react';
import { describe, expect, it } from 'vitest';
import { setup } from './test/harness';


describe('recordings: MP4 export', () => {
  it('converts every camera of the selected recording, shows progress, then offers the MP4', async () => {
    const { daemon, user, pump } = await setup({ hash: '#/recordings' });
    const card = await screen.findByRole('region', { name: 'MP4 video' });
    await user.click(within(card).getByRole('button', { name: 'Convert to MP4 (all cameras)' }));
    await waitFor(() => expect(daemon.calls.filter((c) => c.method === 'POST' && c.path.endsWith('/export'))).toHaveLength(1));
    expect(daemon.exportJob.recording).toBe('20261122-153000');
    await pump(5000);
    await waitFor(() => expect(within(card).getByRole('progressbar', { name: 'MP4 conversion' })).toBeInTheDocument(), { timeout: 3000 });
    expect(within(card).getByRole('button', { name: 'Cancel' })).toBeInTheDocument();
    await pump(20_000);
    await pump(20_000);
    const link = await within(card).findByRole('link', { name: /Download MP4/ }, { timeout: 4000 });
    expect(link.getAttribute('href')).toMatch(/\.mp4$/);
    expect(within(card).queryByRole('button', { name: /Convert to MP4/ })).toBeNull();
  });

  it('pauses while a recording runs', async () => {
    const { daemon, user, pump } = await setup({ hash: '#/recordings' });
    const card = await screen.findByRole('region', { name: 'MP4 video' });
    await user.click(within(card).getByRole('button', { name: 'Convert to MP4 (all cameras)' }));
    await user.click(screen.getByRole('button', { name: 'Start recording' }));
    await pump(1000);
    await waitFor(() => expect(within(card).getByText('Paused while a recording runs')).toBeInTheDocument(), { timeout: 3000 });
    expect(daemon.exportJob.state).toBe('paused');
  });

  it('says why when the coprocessor has no ffmpeg', async () => {
    await setup({ hash: '#/recordings', before: (d) => (d.exportAvailable = false) });
    const card = await screen.findByRole('region', { name: 'MP4 video' });
    expect(within(card).getByText(/ffmpeg is not installed/)).toBeInTheDocument();
    expect(within(card).queryByRole('button', { name: /Convert to MP4/ })).toBeNull();
  });
});
