// 프로틴마왕 오프라인 지원
// 같은 주소의 앱 파일만 저장합니다. 사진 인식(AI) 요청 등 다른 주소로 가는 요청은 건드리지 않습니다.
// 화면 파일은 항상 인터넷에서 최신 버전을 먼저 받고, 인터넷이 없을 때만 저장본을 씁니다.
const CACHE = 'fitlog-v33';
// 시중 제품 DB(fooddb.txt, 약 21MB)는 앱 업데이트와 상관없이 따로 보관: 주소의 ?v= 가 바뀔 때만 새로 받음
const DBCACHE = 'fitlog-fooddb';
const FILES = ['./', './fitlog.html', './fitlog-fx.js', './fitlog-fxdata.js', './manifest.json', './icon-192.png', './icon-512.png'];

self.addEventListener('install', e => {
  e.waitUntil(caches.open(CACHE).then(c => c.addAll(FILES)).then(() => self.skipWaiting()));
});

self.addEventListener('activate', e => {
  e.waitUntil(
    caches.keys()
      .then(keys => Promise.all(keys.filter(k => k !== CACHE && k !== DBCACHE).map(k => caches.delete(k))))
      .then(() => self.clients.claim())
  );
});

self.addEventListener('fetch', e => {
  const req = e.request;
  const url = new URL(req.url);
  if (req.method !== 'GET' || url.origin !== self.location.origin) return;
  if (url.pathname.endsWith('/fooddb.txt')) {
    e.respondWith(caches.open(DBCACHE).then(c => c.match(req).then(hit => hit || fetch(req).then(res => {
      if (res.ok) { const copy = res.clone(); c.keys().then(ks => Promise.all(ks.filter(k => k.url !== req.url).map(k => c.delete(k)))).then(() => c.put(req, copy)); }
      return res;
    }))));
    return;
  }
  e.respondWith(
    fetch(req)
      .then(res => {
        if (res.ok) { const copy = res.clone(); caches.open(CACHE).then(c => c.put(req, copy)); }
        return res;
      })
      .catch(() => caches.match(req, { ignoreSearch: true }).then(r => r || caches.match('./fitlog.html')))
  );
});
