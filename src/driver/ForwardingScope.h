#pragma once

namespace spacecal {

	template <class Key> class ForwardingScope
	{
	public:
		ForwardingScope(ForwardingScope*& current, Key key) : current(current), previous(current), key(key) { current = this; }
		~ForwardingScope() { current = previous; }
		ForwardingScope(const ForwardingScope&) = delete;
		ForwardingScope& operator=(const ForwardingScope&) = delete;

		bool IsNested() const
		{
			for (auto* scope = previous; scope; scope = scope->previous) {
				if (scope->key == key) return true;
			}
			return false;
		}

	private:
		ForwardingScope*& current;
		ForwardingScope* previous;
		Key key;
	};

}
