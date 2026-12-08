'use strict';
// 시험 전에 sandbox를 켠 Chrome이 뜨는지만 확인한다. 실패하면 원인을 그대로 남기고 종료 코드 1(sandbox를 끄는 대체 경로 없음).
const { chromium } = require(process.env.PLAYWRIGHT_DIR || 'playwright-core');
(async () => {
  const browser = await chromium.launch({ executablePath: '/usr/bin/google-chrome', headless: true, chromiumSandbox: true });
  const page = await browser.newPage();
  await page.setContent('<p>sandbox probe</p>');
  console.log('renderer text:', await page.textContent('p'), '| browser', browser.version());
  await new Promise((r) => setTimeout(r, 2500));      // 관찰기가 renderer 상태를 읽을 시간
  await browser.close();
})().catch((e) => { console.error('SANDBOX_LAUNCH_FAILED\n' + e.message); process.exit(1); });
