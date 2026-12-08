async function loadData() {

    try {
        const response = await fetch('hiwonder.json?t=' + new Date().getTime());
        const data = await response.json();

        displayData(data);

        document.getElementById('search').addEventListener('input', e => {

            const term = e.target.value.toLowerCase();

            const filtered = data.filter(item =>
                (item.title || "").toLowerCase().includes(term) ||
                (item.robot || "").toLowerCase().includes(term) ||
                (item.notes || "").toLowerCase().includes(term)
            );

            displayData(filtered);
        });

    } catch (err) {
        console.error("Failed to load JSON:", err);
    }
}


function escapeHtml(text) {
    return text
        .replace(/&/g, "&amp;")
        .replace(/</g, "&lt;")
        .replace(/>/g, "&gt;");
}


/**
 * Notes format (plain text in the JSON):
 *   ```  ...  ```   -> code block
 *   `text`          -> inline code
 *   http(s)://...   -> clickable link
 *   name.png/.jpg/.pdf -> link to local file
 */
function formatNotes(text) {

    if (!text) return "";

    text = escapeHtml(text);

    // Split out fenced code blocks first so nothing inside gets link-ified
    const parts = text.split(/```/);

    return parts.map((part, i) => {

        // odd index = inside a fenced block
        if (i % 2 === 1) {
            return `<pre><code>${part.replace(/^\n/, "").replace(/\n$/, "")}</code></pre>`;
        }

        // inline code
        part = part.replace(/`([^`\n]+)`/g, "<code>$1</code>");

        // web URLs (skip ones already inside an href)
        part = part.replace(/(https?:\/\/[^\s<]+)/g, url =>
            `<a href="${url}" target="_blank" rel="noopener noreferrer">${url}</a>`
        );

        // local files (images / pdfs / zips)
        part = part.replace(/(^|\s)([a-zA-Z0-9_\-\/]+\.(png|jpg|jpeg|pdf|zip))/g,
            (m, pre, file) => `${pre}<a href="${file}" target="_blank">${file}</a>`
        );

        return `<div style="white-space: pre-line;">${part}</div>`;

    }).join("");
}


function displayData(data) {

    const container = document.getElementById('content');

    container.innerHTML = '';

    data.forEach(item => {

        const title = escapeHtml(item.title || "");
        const robot = item.robot ? `<span class="robot">${escapeHtml(item.robot)}</span>` : "";
        const notes = formatNotes(item.notes || "");
        const image = item.image
            ? `<a href="${escapeHtml(item.image)}" target="_blank"><img src="${escapeHtml(item.image)}" alt="${title}"></a>`
            : "";

        container.innerHTML += `
            <div class="card">
                ${robot}
                <h3>${title}</h3>
                ${notes}
                ${image}
            </div>
        `;
    });
}


loadData();
