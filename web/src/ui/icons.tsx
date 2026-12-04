import type { ReactNode } from 'react';

function Svg({ size = 16, children, viewBox = '0 0 16 16', stroke = 1.5 }: { size?: number; children: ReactNode; viewBox?: string; stroke?: number }) {
  return (
    <svg aria-hidden="true" focusable="false" width={size} height={size} viewBox={viewBox} fill="none" stroke="currentColor" strokeWidth={stroke} strokeLinecap="round" strokeLinejoin="round">
      {children}
    </svg>
  );
}

export const IconOverview = () => (
  <Svg>
    <rect x="2" y="2" width="5" height="5" rx="1" />
    <rect x="9" y="2" width="5" height="5" rx="1" />
    <rect x="2" y="9" width="5" height="5" rx="1" />
    <rect x="9" y="9" width="5" height="5" rx="1" />
  </Svg>
);
export const IconCamera = () => (
  <Svg>
    <rect x="1.5" y="4" width="13" height="9" rx="2" />
    <circle cx="8" cy="8.5" r="2.5" />
  </Svg>
);
export const IconCalibrate = () => (
  <Svg>
    <path d="M2 6V3a1 1 0 011-1h3M10 2h3a1 1 0 011 1v3M14 10v3a1 1 0 01-1 1h-3M6 14H3a1 1 0 01-1-1v-3" />
    <path d="M8 6v4M6 8h4" />
  </Svg>
);
export const IconRecord = () => (
  <Svg>
    <circle cx="8" cy="8" r="6" />
    <circle cx="8" cy="8" r="2" fill="currentColor" />
  </Svg>
);
export const IconSettings = () => (
  <Svg>
    <path d="M2 5h8M13 5h1M2 11h1M6 11h8" />
    <circle cx="11.5" cy="5" r="1.5" />
    <circle cx="4.5" cy="11" r="1.5" />
  </Svg>
);
export const IconMenu = () => (
  <Svg size={18}>
    <path d="M2 4h12M2 8h12M2 12h12" />
  </Svg>
);
export const IconClose = () => (
  <Svg stroke={1.6}>
    <path d="M3 3l10 10M13 3L3 13" />
  </Svg>
);
export const IconDownload = () => (
  <Svg size={18} viewBox="0 0 18 18" stroke={1.6}>
    <path d="M9 2v10M5 8l4 4 4-4M3 15h12" />
  </Svg>
);
export const IconTrash = () => (
  <Svg size={18} viewBox="0 0 18 18" stroke={1.6}>
    <path d="M3 5h12M7 5V3h4v2M5 5l1 10h6l1-10" />
  </Svg>
);
export const IconPlay = () => (
  <svg aria-hidden="true" width="14" height="14" viewBox="0 0 14 14" fill="currentColor">
    <path d="M3 1l10 6-10 6z" />
  </svg>
);
export const Logo = () => (
  <svg aria-hidden="true" width="20" height="20" viewBox="0 0 20 20">
    <rect x="1" y="1" width="18" height="18" rx="4" />
    <rect x="6" y="6" width="3.5" height="3.5" />
    <rect x="10.5" y="10.5" width="3.5" height="3.5" />
  </svg>
);
export const IconChevron = ({ open }: { open: boolean }) => (
  <Svg size={14} stroke={1.8}>
    <path d={open ? 'M3 10l5-5 5 5' : 'M3 6l5 5 5-5'} />
  </Svg>
);
