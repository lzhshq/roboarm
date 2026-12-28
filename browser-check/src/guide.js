import './guide.css';

const tabList = document.querySelector('.preview-tabs');
const tabs = Array.from(tabList.querySelectorAll('[role="tab"]'));

for (const panel of document.querySelectorAll('.preview-panel')) {
  const video = panel.querySelector('video');
  const button = panel.querySelector('.preview-play');
  const updateLabel = () => {
    button.textContent = video.paused || video.ended ? '播放片段' : '暂停片段';
  };

  button.hidden = false;
  button.addEventListener('click', () => {
    if (video.paused || video.ended) {
      video.play().catch(() => { button.textContent = '重试播放'; });
    } else {
      video.pause();
    }
  });
  for (const type of ['play', 'pause', 'ended']) video.addEventListener(type, updateLabel);
}

function selectPreview(selected) {
  for (const tab of tabs) {
    const panel = document.getElementById(tab.getAttribute('aria-controls'));
    const video = panel.querySelector('video');
    const active = tab === selected;

    tab.setAttribute('aria-selected', String(active));
    tab.tabIndex = active ? 0 : -1;
    panel.hidden = !active;

    if (!active) {
      video.pause();
    } else if (video.dataset.src && !video.hasAttribute('src')) {
      video.poster = video.dataset.poster;
      video.src = video.dataset.src;
    }
  }
}

for (const [index, tab] of tabs.entries()) {
  tab.addEventListener('click', () => selectPreview(tab));
  tab.addEventListener('keydown', (event) => {
    const nextIndex = {
      ArrowLeft: (index + tabs.length - 1) % tabs.length,
      ArrowRight: (index + 1) % tabs.length,
      Home: 0,
      End: tabs.length - 1,
    }[event.key];

    if (nextIndex === undefined) return;
    event.preventDefault();
    tabs[nextIndex].focus();
    selectPreview(tabs[nextIndex]);
  });
}

tabList.hidden = false;
