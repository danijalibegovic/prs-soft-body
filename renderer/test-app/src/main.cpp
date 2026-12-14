#include "app/Application.h"
#include <spdlog/spdlog.h>
#include <vector>

#include "XpbdClothScene.h"
#include "XpbdSoftBodyScene.h"

int main()
{
    spdlog::info("[TestApp] Starting");

    Application app;
    if (!app.Initialize())
    {
        spdlog::error("[TestApp] Application::Initialize() failed — aborting");
        return -1;
    }

    XpbdClothScene xpbdClothScene;
    XpbdSoftBodyScene xpbdSoftBodyScene;

    bool xpbdClothOk = xpbdClothScene.Setup();
    bool xpbdSoftBodyOk = xpbdSoftBodyScene.Setup();

    if (!xpbdClothOk)
        spdlog::error("[TestApp] XPBD cloth scene disabled");
    if (!xpbdSoftBodyOk)
        spdlog::warn("[TestApp] XPBD scene disabled");

    std::vector<Scene*> scenes;
    if (xpbdClothOk) scenes.push_back(&xpbdClothScene);
    if (xpbdSoftBodyOk) scenes.push_back(&xpbdSoftBodyScene);

    for (Scene* scene : scenes)
        spdlog::info("[TestApp] Loaded {}", scene->GetName());

    if (!scenes.empty())
        app.Run(scenes, 0);
    else
        spdlog::error("[TestApp] No scenes were available to run");

    spdlog::info("[TestApp] Shutting down");
    return 0;
}
