#include "LegacyPlugin.hpp"
#include <algorithm>
#include <array>
#include <dlfcn.h>

namespace legacy {

    namespace {

        constexpr const char* INIT_SYMBOL = "physicsInit";
        constexpr const char* SYNC_IN_SYMBOL = "physicsSyncIn";
        constexpr const char* UPDATE_SYMBOL = "physicsUpdate";
        constexpr const char* NAME_SYMBOL = "getName";
        constexpr std::array REQUIRED_SYMBOLS{INIT_SYMBOL, SYNC_IN_SYMBOL, UPDATE_SYMBOL, NAME_SYMBOL};

        template <typename Function>
        Function symbolOf(void* handle, const char* symbol)
        {
            return reinterpret_cast<Function>(dlsym(handle, symbol));
        }

        bool exportsEverySymbol(void* handle)
        {
            return std::ranges::all_of(REQUIRED_SYMBOLS,
                                       [handle](const char* symbol) { return dlsym(handle, symbol) != nullptr; });
        }

    } // namespace

    std::expected<LegacyPlugin, std::string> LegacyPlugin::open(const std::string& path)
    {
        void* handle = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);

        if (handle == nullptr)
            return std::unexpected(std::string("dlopen failed: ") + dlerror());
        if (!exportsEverySymbol(handle)) {
            dlclose(handle);
            return std::unexpected(path + " does not export the March 2026 physics API");
        }

        LegacyPlugin plugin;
        plugin._init = symbolOf<InitFunction>(handle, INIT_SYMBOL);
        plugin._syncIn = symbolOf<SyncInFunction>(handle, SYNC_IN_SYMBOL);
        plugin._update = symbolOf<UpdateFunction>(handle, UPDATE_SYMBOL);
        plugin._name = symbolOf<NameFunction>(handle, NAME_SYMBOL);
        return plugin;
    }

    void LegacyPlugin::init(LegacyWorld& world) const
    {
        this->_init(&world.registry, &world.dispatcher);
    }

    void LegacyPlugin::syncIn(LegacyWorld& world) const
    {
        this->_syncIn(&world.registry);
    }

    void LegacyPlugin::update(LegacyWorld& world, double timeStep) const
    {
        this->_update(&world.registry, &world.dispatcher, timeStep);
    }

    std::string LegacyPlugin::name() const
    {
        return this->_name();
    }

} // namespace legacy
