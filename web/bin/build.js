/*
 * Builds the dashboard into one self-contained HTML file:
 *   dist/index.html                  served by the dev bridge
 *   ../esp32c3/www/index.html.gz     embedded in the C3 firmware
 */
const esbuild = require("esbuild");
const fs = require("fs");
const path = require("path");
const zlib = require("zlib");

const ROOT = path.join(__dirname, "..");
const ENTRY = path.join(ROOT, "src", "app", "index.js");
const TEMPLATE = path.join(ROOT, "src", "app", "template", "index.html");
const DIST = path.join(ROOT, "dist", "index.html");
const C3_ASSET = path.join(ROOT, "..", "esp32c3", "www", "index.html.gz");

const build = () => {
	return esbuild.build({
		entryPoints: [ENTRY],
		bundle: true,
		minify: true,
		format: "iife",
		target: ["es2020"],
		write: false,
		legalComments: "none"
	})
		.then((result) => {
			const script = result.outputFiles[0].text.replace(/<\/script/g, "<\\/script");
			const html = fs.readFileSync(TEMPLATE, "utf8").replace("/*APP*/", () => script);
			const gz = zlib.gzipSync(html, { level: 9 });

			fs.mkdirSync(path.dirname(DIST), { recursive: true });
			fs.writeFileSync(DIST, html);
			fs.writeFileSync(C3_ASSET, gz);
			console.log("built " + html.length + " bytes, " + gz.length + " gzipped");
		});
};

build().catch((error) => {
	console.error(error);
	process.exit(1);
});
