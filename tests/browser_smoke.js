// Served only by browser_smoke.py, always against an empty, temporary archive.
(async () => {
  const q = selector => document.querySelector(selector);
  const check = (ok, name) => { if (!ok) throw Error(name); };
  const wait = ms => new Promise(resolve => setTimeout(resolve, ms));
  const click = selector => q(selector).click();
  function change(selector, value, event = 'change') {
    const element = q(selector);
    element.value = value;
    element.dispatchEvent(new Event(event, {bubbles:true}));
  }
  async function until(test) {
    for (let i=0; i<450 && !test(); i++) await wait(50);
    check(test(), q('#error').textContent || 'Timeout: ' + String(test));
  }

  await until(() => !q('#detail').hidden);
  check(getComputedStyle(q('#change0')).display !== 'none', 'New obstacle must be visible');
  click('.event');
  check(getComputedStyle(q('#change0')).display === 'none', 'Obstacle before activation');
  click('#next');
  click('#prev');
  click('#play');
  await until(() => +q('#scrub').value > 0);
  click('#play');
  click('#tabChecks');
  click('[data-key=joint]');
  change('#runs', q('#runs').options[3].value);
  change('#scrub', 4, 'input');
  check(q('#moving').style.display === 'none' && q('#speed').textContent === '—', 'Stale telemetry');
  change('#scrub', 6, 'input');
  check(q('#moving').style.display === '' && q('#speed').textContent === '1.00', 'End of data gap');
  click('#history');
  check(q('#list tbody').children.length === 4, 'Default history');
  check(q('#comparison').innerText.includes('采样连续'), 'Comparison of failed checks');
  click('#back');
  click('#execute');
  change('#preset', 'blocked');
  click('#runNow');
  await until(() => !q('#modal').open);
  check(q('#name').textContent.includes('封路') && q('#verdict').textContent.trim() === '通过', 'Expected stop');
  click('#batch');
  change('#preset', 'nominal');
  click('#runNow');
  await until(() => q('#title').textContent === '批量验证结果');
  check(q('#body').innerText.includes('未通过 3 次'), 'Seed 42 campaign');
  click('#cancel');
  click('#record');
  const fixture = await (await fetch('/api/example.json')).text();
  const transfer = new DataTransfer();
  transfer.items.add(new File([fixture], 'fixture.json', {type:'application/json'}));
  q('#file').files = transfer.files;
  click('#runNow');
  await until(() => !q('#modal').open);
  check(q('#source').innerText === '合成记录' && q('#verdict').textContent.trim() === '通过', 'Import');
  click('#history');
  check(q('#list tbody').children.length === 8, 'Updated history');
  const report = await (await fetch('/report.html')).text();
  check(report.includes('OFFLINE_STATE=') && !report.includes('/smoke/'), 'Standalone report');
  document.body.textContent = 'TowLab 浏览器自检通过，可以关闭此页。';
  await fetch('/smoke/passed');
})().catch(error => {
  document.body.textContent = 'TowLab 浏览器自检失败 · ' + error.message;
  return fetch('/smoke/failed');
});
