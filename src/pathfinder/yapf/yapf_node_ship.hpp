/*
 * This file is part of OpenTTD.
 * OpenTTD is free software; you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, version 2.
 * OpenTTD is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details. You should have received a copy of the GNU General Public License along with OpenTTD. If not, see <https://www.gnu.org/licenses/old-licenses/gpl-2.0>.
 */

/** @file yapf_node_ship.hpp Node tailored for ship pathfinding. */

#ifndef YAPF_NODE_SHIP_HPP
#define YAPF_NODE_SHIP_HPP

#include "nodelist.hpp"
#include "yapf_node.hpp"


struct CYapfNodeKeyShip : public CYapfNodeKeyExitDir {
	bool backwards = false;

	inline int CalcHash() const
	{
		return to_underlying(this->exitdir) | (this->tile.base() << 2) | this->backwards << 31;
	}

	inline bool operator==(const CYapfNodeKeyShip &other) const
	{
		return this->tile == other.tile && this->td == other.td && other.backwards == this->backwards;
	}
};

// struct CYapfNodeKeyShip : public CYapfNodeKeyTrackDir {
// 	bool backwards = false;

// 	inline int CalcHash() const
// 	{
// 		return to_underlying(this->td) | (this->tile.base() << 4) | this->backwards << 31;
// 	}

// 	inline bool operator==(const CYapfNodeKeyShip &other) const
// 	{
// 		return this->tile == other.tile && this->td == other.td && other.backwards == this->backwards;
// 	}
// };

/** Yapf Node for ships */
//struct CYapfShipNode : CYapfNodeT<CYapfNodeKeyTrackDir, CYapfShipNode> {
struct CYapfShipNode : CYapfNodeT<CYapfNodeKeyShip, CYapfShipNode> {
};

typedef NodeList<CYapfShipNode, 10, 12> CShipNodeList;

#endif /* YAPF_NODE_SHIP_HPP */
