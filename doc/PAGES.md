# Publish the team documentation

Edit Markdown in `docs/` and navigation in `mkdocs.yml`. MkDocs Material builds a searchable site under `build/site/`. The Android build does not require Python.

## Preview and verify

Install [uv](https://docs.astral.sh/uv/getting-started/installation/). From the repository root:

```sh
uvx --with mkdocs-material==9.7.1 mkdocs==1.6.1 build --strict
./gradlew -I doc/check-examples.gradle :TeamCode:checkGuideExamples
uvx --with mkdocs-material==9.7.1 mkdocs==1.6.1 serve
```

Open `http://127.0.0.1:8000/` and follow the URL printed by MkDocs. Check navigation, search and code blocks. Stop with Ctrl+C. The opt-in Gradle task extracts the practice class and a second version with the optional flywheel block. It compiles both under `build/doc-examples/` without adding classes to the APK.

## Publish a revision

From a clean, reviewed checkout, verify that `origin` points to `Aedificatores8581/FtcRobotController24481`. The following command builds the site and pushes **only the generated site** to `gh-pages`. Do not edit the generated branch by hand.

```sh
uvx --with mkdocs-material==9.7.1 mkdocs==1.6.1 gh-deploy --strict --remote-name origin --remote-branch gh-pages
```

For first-time setup, a repository maintainer must open [Settings → Pages](https://github.com/Aedificatores8581/FtcRobotController24481/settings/pages). Under **Build and deployment**, choose **Deploy from a branch**, select `gh-pages` and `/(root)`, then select **Save**. Do not select `master/docs`: that folder contains Markdown source, not the built site.

Check the **pages build and deployment** run in Actions. When it succeeds, verify the [home page](https://aedificatores8581.github.io/FtcRobotController24481/) and [TeleOp tutorial](https://aedificatores8581.github.io/FtcRobotController24481/teleop-migration/). Repeat the publish command after documentation changes merge; merging source alone does not refresh `gh-pages`.
