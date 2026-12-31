// IndexedDB avoids sessionStorage quota failures on a full 60 s record.
const open = () =>
  new Promise((resolve, reject) => {
    const r = indexedDB.open("RoboArm-runs", 1);
    r.onupgradeneeded = () => r.result.createObjectStore("runs");
    r.onsuccess = () => resolve(r.result);
    r.onerror = () => reject(r.error);
  });
export async function saveLastRun(record) {
  const db = await open();
  try {
    await new Promise((resolve, reject) => {
      const tx = db.transaction("runs", "readwrite");
      tx.objectStore("runs").put(record, "previous-compliance");
      tx.oncomplete = resolve;
      tx.onerror = () => reject(tx.error);
    });
  } finally {
    db.close();
  }
}
export async function loadLastRun() {
  const db = await open();
  try {
    return await new Promise((resolve, reject) => {
      const r = db
        .transaction("runs")
        .objectStore("runs")
        .get("previous-compliance");
      r.onsuccess = () => resolve(r.result ?? null);
      r.onerror = () => reject(r.error);
    });
  } finally {
    db.close();
  }
}
