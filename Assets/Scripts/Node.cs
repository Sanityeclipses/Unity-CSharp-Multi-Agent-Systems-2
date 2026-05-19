using System.Collections.Generic;
using UnityEngine;

// --- PATHFINDING --- 
#region
// the nodes for pathfinding
public class Node
{
    public Vector3 position;
    public float angle;
    public List<Node> neighbors;
    public Node parent;
    public List<Node> children;
    public bool isTightCorner;
    public bool isChecked;
    public bool isClosed;
    public float gCost;
    public float hCost;
    public float fCost { get { return gCost + hCost; } }

    public Node(Vector3 position, Vector3 endPosition, float angle = -1000)
    {
        this.position = position;
        this.hCost = Vector3.Distance(position, endPosition);
        this.angle = angle;
        this.parent = null;
        this.children = new List<Node>();
        this.isTightCorner = false;
        this.isChecked = false;
        this.isClosed = false;
        this.neighbors = new List<Node>();
    }

    // find where the node is
    public override string ToString()
    {
        return "Node at: " + this.position.ToString();
    }

    // see if two nodes are equivalent
    public override bool Equals(object obj)
    {
        Node other = obj as Node;
        return other != null && this.position.Equals(other.position);
    }

    // return the hash code from this nodes position
    public override int GetHashCode()
    {
        return this.position.GetHashCode();
    }

    // set its parent and get the angle between
    public void setParent(Node parent)
    {
        parent.children.Remove(this);
        this.parent = parent;
        parent.children.Add(this);
        calcAngle();
    }

    // get the clamped angle between them
    private void calcAngle()
    {
        if (this.parent != null)
        {
            Vector3 diff = this.position - parent.position;
            this.angle = clampRot(Mathf.Atan2(diff.z, diff.x));
        }
    }

    // keeps values between -pi, +pi
    public float clampRot(float radians)
    {
        return ((radians + Mathf.PI) % (2 * Mathf.PI)) - Mathf.PI;
    }

    // update cost based on distance, parent cost, and angle
    public void updateCost()
    {
        this.gCost = Vector3.Distance(this.position, parent.position) + parent.gCost;
        calcAngle();
        if (this.angle != -1000)
        {
            this.gCost += Mathf.Abs(this.angle - parent.angle) * 10;
        }
    }

    // get the cost of a node at our position, with a different parent and end position
    public float testCost(Node testParent, Vector3 endPosition)
    {
        Node n1 = new Node(this.position, endPosition);
        n1.setParent(testParent);
        n1.updateCost();
        return n1.fCost;
    }

    // return true if the carPos is past this position
    public bool objectIsPast(Vector3 carPos)
    {
        return Vector3.Dot(carPos - this.position, new Vector3(Mathf.Cos(this.angle), 0, Mathf.Sin(this.angle))) > 0;
    }
}
#endregion