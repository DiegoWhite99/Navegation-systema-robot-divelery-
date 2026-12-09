// Tema claro/oscuro antes de pintar (sin parpadeo). «auto» sigue al sistema operativo.
(function () {
  var t = 'auto';
  try { t = localStorage.getItem('rd_tema') || 'auto'; } catch (e) {}
  var oscuro = t === 'oscuro' || (t === 'auto' && window.matchMedia && matchMedia('(prefers-color-scheme: dark)').matches);
  document.documentElement.setAttribute('data-tema', oscuro ? 'oscuro' : 'claro');
  try {
    var a = localStorage.getItem('rd_acento');
    if (a && /^#[0-9a-f]{6}$/i.test(a)) document.documentElement.style.setProperty('--acento', a);
  } catch (e) {}
})();
