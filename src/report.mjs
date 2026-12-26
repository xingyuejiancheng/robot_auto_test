import { writeFile } from 'node:fs/promises';
import { join } from 'node:path';

const escape = (value) =>
  String(value)
    .replace(/[\x00-\x08\x0b\x0c\x0e-\x1f]/g, '')
    .replaceAll('&', '&amp;')
    .replaceAll('<', '&lt;')
    .replaceAll('>', '&gt;')
    .replaceAll('"', '&quot;');

export async function publish(dir, rows) {
  const failures = rows.filter((r) => r.status !== 'PASS').length;
  const xml = [],
    html = [];
  for (const { name, status, durationMs = 0, ...detail } of rows) {
    const body = escape(JSON.stringify(detail, null, 2));
    xml.push(
      '<testcase name="' +
        escape(name) +
        '" time="' +
        durationMs / 1000 +
        '">' +
        (status === 'PASS'
          ? ''
          : '<failure message="' + escape(status) + '">' + body + '</failure>') +
        '</testcase>',
    );
    html.push(
      '<details ' +
        (status === 'PASS' ? '' : 'open') +
        '><summary><b class="' +
        escape(status) +
        '">' +
        escape(status) +
        '</b> ' +
        escape(name) +
        ' · ' +
        durationMs +
        ' ms</summary><pre>' +
        body +
        '</pre></details>',
    );
  }
  await writeFile(
    join(dir, 'junit.xml'),
    '<testsuite name="robot" tests="' +
      rows.length +
      '" failures="' +
      failures +
      '">' +
      xml.join('\n') +
      '</testsuite>',
  );
  await writeFile(
    join(dir, 'index.html'),
    '<!doctype html><meta charset="utf-8"><title>Robot regression</title>' +
      '<style>body{font:17px system-ui;margin:5% auto;max-width:960px;background:#f4f7fa;color:#18304a}details{background:white;padding:18px;margin:10px;border-radius:10px}summary{cursor:pointer}b{color:#ae342c;margin-right:14px}.PASS{color:#06705b}pre{overflow:auto;font-size:14px}</style>' +
      '<h1>Robot regression</h1><p>' +
      (rows.length - failures) +
      ' / ' +
      rows.length +
      ' sessions passed</p>' +
      html.join(''),
  );
}
