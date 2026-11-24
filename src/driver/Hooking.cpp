#include "Hooking.h"

std::map<std::string, IHook*> IHook::hooks;

bool IHook::Exists(const std::string& name)
{
	return hooks.find(name) != hooks.end();
}

void IHook::Register(IHook* hook)
{
	hooks[hook->name] = hook;
	hook->registered.store(true, std::memory_order_release);
}

void IHook::Unregister(IHook* hook)
{
	hooks.erase(hook->name);
	hook->registered.store(false, std::memory_order_release);
}

bool IHook::DisableAll()
{
	for (auto& hook : hooks) {
		hook.second->QueueDisable();
	}
	if (MH_ApplyQueued() == MH_OK) {
		for (auto& hook : hooks) {
			hook.second->MarkUnhooked();
		}
		return true;
	}
	bool all = true;
	for (auto& hook : hooks) {
		all = hook.second->DisableNow() && all;
	}
	return all;
}

void IHook::DestroyAll()
{
	for (auto& hook : hooks) {
		hook.second->Destroy();
		hook.second->registered.store(false, std::memory_order_release);
	}
	hooks.clear();
}
