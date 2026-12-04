import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import './fonts.css';
import './styles.css';
import App from './App';

window.addEventListener('unhandledrejection', (e) => {
  // Every request path catches its own errors; anything landing here is a bug, but must not break the UI.
  console.error('unhandled rejection', e.reason);
  e.preventDefault();
});

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <App />
  </StrictMode>,
);
